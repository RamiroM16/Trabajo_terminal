"""Comparador visual 3D interactivo en MuJoCo: Maestro Analítico vs. Redes QAT Integer-Only.

Soporta dos modos de visualización en tiempo real (1 kHz física, ~60 FPS visor):
  1. Superpuesto / Fantasma (por defecto con 1 red):
       - Brazo fantasma cian semitransparente: Controlador Maestro Analítico (Par Calculado).
       - Brazo sólido original: Red Neuronal QAT Integer-Only (emulación bit-exact FPGA).
       Permite ver al milímetro cualquier desfase o error de seguimiento en vivo.
  2. Lado a lado (--side-by-side o al pasar varias redes, ej. --archs A1 A3 A9):
       - Coloca el Maestro Analítico y cada red seleccionada en paralelo ejecutando
         exactamente las mismas trayectorias de prueba en sincronía.

Uso desde la raíz del repositorio:
  # Superpuesto (Fantasma Maestro vs Red A3 sólida) sobre trayectorias de Test inéditas:
  franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/compare_visual.py --archs A3

  # Lado a lado: Maestro vs A1 vs A3 vs A9 en paralelo:
  franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/compare_visual.py --archs A1 A3 A9 --side-by-side

  # Con velocidad 1.5x o sobre trayectorias nuevas generadas al vuelo:
  franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/compare_visual.py --archs A1 --speed 1.5 --source demo
"""

import argparse
import copy
from pathlib import Path
import pickle
import sys
import time
from typing import List, Tuple
import xml.etree.ElementTree as ET

import mujoco
import mujoco.viewer
import numpy as np

SIM_DIR = Path(__file__).resolve().parent
WS_DIR = SIM_DIR.parent
sys.path.insert(0, str(SIM_DIR))
sys.path.insert(0, str(WS_DIR / "ml_qat"))

from data_utils import InputQuantizer
from panda_config import DT, KD_NOMINAL, KP_NOMINAL, MAX_TORQUE_RATE, N_JOINTS, PANDA_TORQUE_XML, TAU_MAX
from panda_simulator import PandaTorqueSimulator, franka_limit_rate
from quant_ops import IntegerOnlyModel
from trajectory_generator import HybridTrajectoryPlanner


def build_multi_panda_visual_xml(
    arm_specs: List[Tuple[str, Tuple[float, float, float], bool, Tuple[float, float, float, float]]],
) -> Tuple[str, str]:
    """Construye un XML MJCF de visualización pura con N brazos Panda sin colisión entre sí.

    Cada entrada en `arm_specs` es: (prefix, (x, y, z), tint_all_geoms, rgba_tint).
    Devuelve (xml_string, base_dir_for_meshes).
    """
    tree = ET.parse(PANDA_TORQUE_XML)
    root = tree.getroot()

    # Resolver meshdir absoluto para que from_xml_string cargue las mallas sin problemas
    compiler = root.find("compiler")
    abs_meshdir = str((PANDA_TORQUE_XML.parent / compiler.attrib["meshdir"]).resolve())
    compiler.attrib["meshdir"] = abs_meshdir

    asset = root.find("asset")
    worldbody = root.find("worldbody")
    orig_link0 = worldbody.find("body[@name='link0']")
    worldbody.remove(orig_link0)

    # Eliminar actuadores y contactos en el modelo puramente visual (la física corre aparte en cada simulador)
    for tag in ("actuator", "contact", "keyframe"):
        el = root.find(tag)
        if el is not None:
            root.remove(el)

    for prefix, pos_xyz, tint_all, rgba in arm_specs:
        mat_name = f"{prefix}_tint_mat"
        if tint_all:
            ET.SubElement(
                asset,
                "material",
                {
                    "name": mat_name,
                    "rgba": f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} {rgba[3]:.3f}",
                    "specular": "0.3",
                    "shininess": "0.2",
                },
            )

        arm_body = copy.deepcopy(orig_link0)
        arm_body.attrib["pos"] = f"{pos_xyz[0]:.3f} {pos_xyz[1]:.3f} {pos_xyz[2]:.3f}"

        # Prefijar nombres y desactivar colisiones/geometrías de colisión en el modelo visual
        for elem in arm_body.iter():
            if "name" in elem.attrib:
                elem.attrib["name"] = f"{prefix}_{elem.attrib['name']}"
            if elem.tag == "geom":
                if elem.attrib.get("class") == "panda/collision":
                    # Ocultar mallas de colisión en la escena visual
                    elem.attrib["rgba"] = "0 0 0 0"
                    elem.attrib["contype"] = "0"
                    elem.attrib["conaffinity"] = "0"
                else:
                    elem.attrib["contype"] = "0"
                    elem.attrib["conaffinity"] = "0"
                    if tint_all:
                        elem.attrib["material"] = mat_name
            elif elem.tag == "site":
                elem.attrib["rgba"] = f"{rgba[0]:.3f} {rgba[1]:.3f} {rgba[2]:.3f} 0.9"
                elem.attrib["size"] = "0.010"

        worldbody.append(arm_body)

    return ET.tostring(root, encoding="unicode"), abs_meshdir


def load_segments(source: str, seed: int, test_pkl: Path):
    if source == "test" and test_pkl.exists():
        with open(test_pkl, "rb") as f:
            segs = pickle.load(f)
        return segs, "trayectorias Test inéditas (panda_sim_15min)"
    planner = HybridTrajectoryPlanner(seed=seed)
    segs = planner.generate_campaign(
        total_duration_sec=40.0,
        poly7_ratio=0.55,
        excitation_prob=0.0,
        poly7_hops_per_traj=3,
        fourier_duration_range=(15.0, 18.0),
        close_loop=True,
    )
    return segs, "campaña continua demo (Poly7 + Fourier)"


def run_comparison(
    arch_ids: List[str],
    side_by_side: bool = False,
    source: str = "test",
    speed: float = 1.0,
    seed: int = 42,
    dry_run: bool = False,
    results_dir: str = "",
) -> None:
    if results_dir:
        res_base = Path(results_dir)
    else:
        v2_dir = WS_DIR / "ml_qat" / "results_v2"
        res_base = v2_dir if (v2_dir / "artifacts" / "input_quantizer.npz").exists() else (WS_DIR / "ml_qat" / "results")
    art_dir = res_base / "artifacts"
    in_quant = InputQuantizer.load_npz(art_dir / "input_quantizer.npz")
    nn_models = {aid: IntegerOnlyModel.load_npz(art_dir / f"{aid}_integer_only.npz") for aid in arch_ids}

    test_pkl = (
        WS_DIR / "data" / "panda_sim_30min_v2_test_segments.pkl"
        if "v2" in str(res_base) and (WS_DIR / "data" / "panda_sim_30min_v2_test_segments.pkl").exists()
        else WS_DIR / "data" / "panda_sim_15min_test_segments.pkl"
    )
    segments, src_desc = load_segments(source=source, seed=seed, test_pkl=test_pkl)

    # Si hay más de 1 red, activamos side-by-side automáticamente para distinguirlas bien
    if len(arch_ids) > 1:
        side_by_side = True

    # Definir brazos a renderizar: [Maestro Analítico] + [cada red seleccionada]
    arm_specs = []
    if not side_by_side:
        # Modo Superpuesto: ambos en (0, 0, 0) — Maestro = fantasma cian translúcido, Red = brazo sólido
        arm_specs.append(("master", (0.0, 0.0, 0.0), True, (0.05, 0.72, 1.00, 0.34)))
        arm_specs.append((arch_ids[0], (0.0, 0.0, 0.0), False, (0.95, 0.45, 0.05, 1.0)))
    else:
        # Modo Lado a Lado a lo largo del eje Y (separación 1.15 m)
        palette = [
            (0.05, 0.72, 1.00, 0.90),  # Maestro (azul/cian)
            (0.95, 0.45, 0.05, 1.00),  # Red 1 (original sólido + brida naranja)
            (0.15, 0.80, 0.35, 0.95),  # Red 2 (verde)
            (0.85, 0.25, 0.85, 0.95),  # Red 3 (magenta)
            (0.95, 0.80, 0.10, 0.95),  # Red 4 (amarillo)
        ]
        n_arms = 1 + len(arch_ids)
        spacing = 1.15
        y_offsets = [(i - (n_arms - 1) / 2.0) * spacing for i in range(n_arms)]
        arm_specs.append(("master", (0.0, y_offsets[0], 0.0), True, palette[0]))
        for idx, aid in enumerate(arch_ids):
            # Primera red mantiene colores originales del Panda; adicionales llevan tinte suave distintivo
            tint = idx > 0
            rgba = palette[(idx + 1) % len(palette)]
            arm_specs.append((aid, (0.0, y_offsets[idx + 1], 0.0), tint, rgba))

    xml_str, _ = build_multi_panda_visual_xml(arm_specs)
    vis_model = mujoco.MjModel.from_xml_string(xml_str)
    vis_data = mujoco.MjData(vis_model)

    # Simuladores físicos 100% independientes (cero interferencia entre brazos)
    sim_master = PandaTorqueSimulator()
    sim_nns = {aid: PandaTorqueSimulator() for aid in arch_ids}

    if dry_run:
        # Verificar 20 pasos de física sincronizada y actualización visual
        seg = segments[0]
        sim_master.reset(seg.q_start)
        for s in sim_nns.values():
            s.reset(seg.q_start)
        tau_p_m = np.zeros(N_JOINTS)
        tau_p_nn = {aid: np.zeros(N_JOINTS) for aid in arch_ids}
        for k in range(20):
            q_d, dq_d, ddq_d = seg.q_d[k], seg.dq_d[k], seg.ddq_d[k]
            qm, dqm = sim_master.data.qpos[:N_JOINTS].copy(), sim_master.data.qvel[:N_JOINTS].copy()
            tm, gm = sim_master.compute_master_torque(qm, dqm, q_d, dq_d, ddq_d, KP_NOMINAL, KD_NOMINAL)
            tau_p_m = franka_limit_rate(tm, tau_p_m, MAX_TORQUE_RATE, DT)
            sim_master.data.ctrl[:N_JOINTS] = np.clip(tau_p_m + gm, -TAU_MAX, TAU_MAX)
            mujoco.mj_step(sim_master.model, sim_master.data)

            vis_data.qpos[0:N_JOINTS] = sim_master.data.qpos[:N_JOINTS]
            for idx, aid in enumerate(arch_ids):
                sn = sim_nns[aid]
                qn, dqn = sn.data.qpos[:N_JOINTS].copy(), sn.data.qvel[:N_JOINTS].copy()
                _, _, gn = sn.get_dynamics()
                x = np.concatenate([qn, dqn, q_d - qn, dq_d - dqn, ddq_d])
                tn = nn_models[aid].predict_torques_nm(in_quant.quantize_int8(x))
                tau_p_nn[aid] = franka_limit_rate(tn, tau_p_nn[aid], MAX_TORQUE_RATE, DT)
                sn.data.ctrl[:N_JOINTS] = np.clip(tau_p_nn[aid] + gn, -TAU_MAX, TAU_MAX)
                mujoco.mj_step(sn.model, sn.data)
                vis_data.qpos[(idx + 1) * N_JOINTS : (idx + 2) * N_JOINTS] = sn.data.qpos[:N_JOINTS]
            mujoco.mj_kinematics(vis_model, vis_data)
        print(
            f"Dry-run OK | Modo={'Lado a lado' if side_by_side else 'Superpuesto (Fantasma)'} | "
            f"Brazos={[a[0] for a in arm_specs]} | Fuente={src_desc} ({len(segments)} tray.)"
        )
        return

    print("=" * 78)
    print(f"COMPARADOR 3D MUJOCO (1 kHz) — Fuente: {src_desc}")
    if not side_by_side:
        print(f"  • Brazo FANTASMA CIAN TRANSLÚCIDO : Maestro Analítico (Par Calculado sin g(q))")
        print(f"  • Brazo SÓLIDO BLANCO/GRIS        : Red Neuronal Integer-Only {arch_ids[0]} (FPGA bit-exact)")
    else:
        print("  • Disposición Lado a Lado (izquierda -> derecha):")
        for name, pos, _, _ in arm_specs:
            rol = "Maestro Analítico (cian)" if name == "master" else f"Red Integer-Only {name}"
            print(f"      y={pos[1]:+5.2f} m : {rol}")
    print("Controles: izq=rotar | der=mover | rueda=zoom | Esc=salir")
    print("=" * 78)

    render_every = 16
    with mujoco.viewer.launch_passive(vis_model, vis_data) as viewer:
        viewer.cam.azimuth = 180.0 if side_by_side else 135.0
        viewer.cam.elevation = -20.0
        viewer.cam.distance = (1.65 + 0.65 * len(arch_ids)) if side_by_side else 1.55
        viewer.cam.lookat[:] = [0.15, 0.0, 0.45]
        viewer.opt.sitegroup[4] = 1

        seg_idx = 0
        while viewer.is_running():
            seg = segments[seg_idx]
            # En fuente 'test' cada trayectoria es independiente; en 'demo' es continua
            if source == "test" or seg_idx == 0:
                sim_master.reset(seg.q_start)
                tau_p_m = np.zeros(N_JOINTS, dtype=np.float64)
                tau_p_nn = {aid: np.zeros(N_JOINTS, dtype=np.float64) for aid in arch_ids}
                for sn in sim_nns.values():
                    sn.reset(seg.q_start)

            print(f"\n▶ Trayectoria ID {seg.trajectory_id} ({seg.traj_type}, {len(seg.t)*DT:.1f} s)")
            err_sq_m = 0.0
            err_sq_nn = {aid: 0.0 for aid in arch_ids}
            diff_vs_master_sq = {aid: 0.0 for aid in arch_ids}
            max_diff_mm = {aid: 0.0 for aid in arch_ids}

            t_wall_start = time.perf_counter()
            steps_done = 0

            for k in range(len(seg.t)):
                if not viewer.is_running():
                    break
                q_d, dq_d, ddq_d = seg.q_d[k], seg.dq_d[k], seg.ddq_d[k]

                # 1. Paso del Maestro Analítico
                qm = sim_master.data.qpos[:N_JOINTS].copy()
                dqm = sim_master.data.qvel[:N_JOINTS].copy()
                tm, gm = sim_master.compute_master_torque(qm, dqm, q_d, dq_d, ddq_d, KP_NOMINAL, KD_NOMINAL)
                tau_p_m = franka_limit_rate(tm, tau_p_m, MAX_TORQUE_RATE, DT)
                sim_master.data.ctrl[:N_JOINTS] = np.clip(tau_p_m + gm, -TAU_MAX, TAU_MAX)
                err_sq_m += float(np.mean((q_d - qm) ** 2))
                mujoco.mj_step(sim_master.model, sim_master.data)
                flange_m = sim_master.data.site_xpos[sim_master.flange_site_id].copy()

                vis_data.qpos[0:N_JOINTS] = sim_master.data.qpos[:N_JOINTS]

                # 2. Paso de cada Red Neuronal Integer-Only (35 entradas cinemáticas -> 7 torques sin g(q))
                for idx, aid in enumerate(arch_ids):
                    sn = sim_nns[aid]
                    qn = sn.data.qpos[:N_JOINTS].copy()
                    dqn = sn.data.qvel[:N_JOINTS].copy()
                    _, _, gn = sn.get_dynamics()
                    x = np.concatenate([qn, dqn, q_d - qn, dq_d - dqn, ddq_d])
                    tn = nn_models[aid].predict_torques_nm(in_quant.quantize_int8(x))
                    tau_p_nn[aid] = franka_limit_rate(tn, tau_p_nn[aid], MAX_TORQUE_RATE, DT)
                    sn.data.ctrl[:N_JOINTS] = np.clip(tau_p_nn[aid] + gn, -TAU_MAX, TAU_MAX)

                    err_sq_nn[aid] += float(np.mean((q_d - qn) ** 2))
                    diff_vs_master_sq[aid] += float(np.mean((qm - qn) ** 2))
                    mujoco.mj_step(sn.model, sn.data)

                    flange_n = sn.data.site_xpos[sn.flange_site_id]
                    dist_mm = float(np.linalg.norm(flange_n - flange_m) * 1000.0)
                    if dist_mm > max_diff_mm[aid]:
                        max_diff_mm[aid] = dist_mm

                    vis_data.qpos[(idx + 1) * N_JOINTS : (idx + 2) * N_JOINTS] = sn.data.qpos[:N_JOINTS]

                steps_done += 1
                if k % render_every == 0:
                    mujoco.mj_kinematics(vis_model, vis_data)
                    viewer.sync()
                    target_wall = (k * DT) / max(speed, 0.05)
                    sleep_s = target_wall - (time.perf_counter() - t_wall_start)
                    if sleep_s > 0:
                        time.sleep(sleep_s)

            if steps_done > 0:
                rmse_m = np.sqrt(err_sq_m / steps_done) * 1e3
                print(f"  Maestro Analítico : RMSE={rmse_m:.3f} mrad")
                for aid in arch_ids:
                    rmse_n = np.sqrt(err_sq_nn[aid] / steps_done) * 1e3
                    diff_m = np.sqrt(diff_vs_master_sq[aid] / steps_done) * 1e3
                    print(
                        f"  Red {aid:3s} (INT8)    : RMSE={rmse_n:.2f} mrad | "
                        f"Diferencia vs Maestro={diff_m:.2f} mrad (brida máx={max_diff_mm[aid]:.1f} mm)"
                    )

            seg_idx = (seg_idx + 1) % len(segments)


def main():
    parser = argparse.ArgumentParser(description="Comparador visual 3D MuJoCo: Maestro vs Redes QAT Integer-Only.")
    parser.add_argument(
        "--archs",
        nargs="+",
        default=["A3"],
        help="Una o varias arquitecturas entrenadas (ej. --archs A3  o  --archs A1 A3 A9).",
    )
    parser.add_argument(
        "--side-by-side",
        action="store_true",
        help="Colocar los brazos lado a lado en lugar de superpuestos (automático si hay >1 red).",
    )
    parser.add_argument(
        "--source",
        choices=["test", "demo"],
        default="test",
        help="'test' usa las 6 trayectorias Test inéditas; 'demo' genera una campaña continua al vuelo.",
    )
    parser.add_argument("--speed", type=float, default=1.0, help="Velocidad de reproducción (1.0 = tiempo real).")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--results-dir", type=str, default="", help="Carpeta de resultados/artefactos (por defecto usa results_v2 si existe).")
    parser.add_argument("--dry-run", action="store_true", help="Verifica el ensamblaje 3D y física sin abrir ventana.")
    args = parser.parse_args()

    run_comparison(
        arch_ids=args.archs,
        side_by_side=args.side_by_side,
        source=args.source,
        speed=args.speed,
        seed=args.seed,
        dry_run=args.dry_run,
        results_dir=args.results_dir,
    )


if __name__ == "__main__":
    main()
