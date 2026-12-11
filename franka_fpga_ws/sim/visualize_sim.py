"""Visualizador 3D interactivo en tiempo real (MuJoCo Viewer) para el
Franka Emika Panda a 1 kHz.

Permite inspeccionar visualmente las trayectorias híbridas (polinomios de 7.°
orden y series de Fourier ventaneadas), la separación respecto a la mesa (z=0),
el comportamiento bajo excitación de error y los límites asimétricos de J4/J6.

Uso desde la raíz del repositorio:
    franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/visualize_sim.py
    franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/visualize_sim.py --mode fourier --speed 1.5
    franka_fpga_ws/.venv/bin/python franka_fpga_ws/sim/visualize_sim.py --mode poly7 --excited
"""

import argparse
from pathlib import Path
import sys
import time
import mujoco
import mujoco.viewer
import numpy as np

from panda_config import (
    DT,
    KD_NOMINAL,
    KP_NOMINAL,
    MAX_TORQUE_RATE,
    N_JOINTS,
    Q_MECH_MAX,
    Q_MECH_MIN,
    TAU_MAX,
)
from panda_simulator import PandaTorqueSimulator, franka_limit_rate
from trajectory_generator import HybridTrajectoryPlanner

SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM_DIR.parent / "ml_qat"))


def sample_unknown_physical_init(planner: HybridTrajectoryPlanner, seed: int) -> np.ndarray:
    """Simula una postura física arbitraria desconocida al encender el robot."""
    rng = np.random.default_rng(seed + 999)
    for _ in range(500):
        q_cand = rng.uniform(Q_MECH_MIN + 0.15, Q_MECH_MAX - 0.15)
        ok, _ = planner.safety_filter.check_config_homing(q_cand)
        if ok:
            return q_cand
    raise RuntimeError("No se pudo muestrear una postura inicial desconocida segura.")


def build_demo_segments(
    mode: str,
    seed: int,
    excited: bool,
    duration: float,
    close_loop: bool,
    q_init=None,
    random_init: bool = False,
):
    """Genera trayectorias 100% continuas listas para visualizar según el modo elegido."""
    planner = HybridTrajectoryPlanner(seed=seed)
    if random_init and q_init is None:
        q_init = sample_unknown_physical_init(planner, seed=seed)
        print(f"Postura inicial arbitraria simulada (q_init): {np.round(q_init, 3)}")

    if mode == "poly7":
        segs = planner.generate_campaign(
            total_duration_sec=duration,
            poly7_ratio=1.0,
            excitation_prob=1.0 if excited else 0.0,
            poly7_hops_per_traj=4,
            close_loop=close_loop,
            q_init=q_init,
        )
    elif mode == "fourier":
        segs = planner.generate_campaign(
            total_duration_sec=duration,
            poly7_ratio=0.0,
            excitation_prob=1.0 if excited else 0.0,
            fourier_duration_range=(15.0, 18.0),
            close_loop=close_loop,
            q_init=q_init,
        )
    else:
        segs = planner.generate_campaign(
            total_duration_sec=duration,
            poly7_ratio=0.55,
            excitation_prob=1.0 if excited else 0.0,
            poly7_hops_per_traj=3,
            fourier_duration_range=(15.0, 18.0),
            close_loop=close_loop,
            q_init=q_init,
        )
    return segs


def run_interactive_viewer(
    mode: str = "both",
    speed: float = 1.0,
    seed: int = 42,
    excited: bool = False,
    duration: float = 40.0,
    loop: bool = True,
    q_init=None,
    random_init: bool = False,
    arch_id: str = "",
) -> None:
    sim = PandaTorqueSimulator()
    segments = build_demo_segments(
        mode=mode,
        seed=seed,
        excited=excited,
        duration=duration,
        close_loop=loop,
        q_init=q_init,
        random_init=random_init,
    )

    int_model = None
    in_quant = None
    if arch_id:
        from data_utils import InputQuantizer
        from quant_ops import IntegerOnlyModel

        art_dir = SIM_DIR.parent / "ml_qat" / "results" / "artifacts"
        int_model = IntegerOnlyModel.load_npz(art_dir / f"{arch_id}_integer_only.npz")
        in_quant = InputQuantizer.load_npz(art_dir / "input_quantizer.npz")
        print(f"Controlador activo: RED NEURONAL INTEGER-ONLY {arch_id} (emulación bit-exact FPGA)")
    else:
        print("Controlador activo: MAESTRO ANALÍTICO (Par Calculado C++ equivalente)")

    # Si hubo homing inicial, el bucle infinito repite a partir del segmento posterior al homing
    loop_restart_idx = 1 if (segments and segments[0].traj_type == "homing") else 0

    print(
        f"Cargados {len(segments)} segmentos continuos (cero saltos) para visualización 3D "
        f"(speed={speed}x, excited={excited})."
    )
    print("Controles del visor MuJoCo: arrastre izq=rotar | der=mover | rueda=zoom | Espacio=pausar | Esc=salir")

    render_every = 16  # ~62.5 FPS con simulación física a 1000 Hz
    # El robot se inicializa UNA SOLA VEZ al arrancar (jamás se reinicia entre trayectorias)
    sim.reset(segments[0].q_start)
    tau_prev = np.zeros(N_JOINTS, dtype=np.float64)

    with mujoco.viewer.launch_passive(sim.model, sim.data) as viewer:
        # Configurar cámara inicial con buena perspectiva del brazo y la mesa
        viewer.cam.azimuth = 135.0
        viewer.cam.elevation = -22.0
        viewer.cam.distance = 1.65
        viewer.cam.lookat[:] = [0.15, 0.0, 0.45]

        # Mostrar el marco/sitio de la brida (flange_site) y puntos de contacto si existieran
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_CONTACTPOINT] = True
        viewer.opt.sitegroup[4] = 1

        seg_idx = 0
        while viewer.is_running():
            seg = segments[seg_idx]
            print(
                f"\n▶ Segmento ID {seg.trajectory_id} | tipo={seg.traj_type} | "
                f"duración={len(seg.t)*DT:.1f} s | excitación={seg.excited_error}"
            )

            t_wall_start = time.perf_counter()
            max_err = 0.0
            min_z = float("inf")
            collisions = 0

            for k in range(len(seg.t)):
                if not viewer.is_running():
                    break

                q = sim.data.qpos[:N_JOINTS].copy()
                dq = sim.data.qvel[:N_JOINTS].copy()
                q_d = seg.q_d[k]
                dq_d = seg.dq_d[k]
                ddq_d = seg.ddq_d[k]

                if int_model is not None and in_quant is not None:
                    _, _, g = sim.get_dynamics()
                    x_vec = np.concatenate([q, dq, q_d - q, dq_d - dq, ddq_d])
                    tau_raw = int_model.predict_torques_nm(in_quant.quantize_int8(x_vec))
                else:
                    tau_raw, g = sim.compute_master_torque(
                        q, dq, q_d, dq_d, ddq_d, KP_NOMINAL, KD_NOMINAL
                    )
                tau_safe = franka_limit_rate(tau_raw, tau_prev, MAX_TORQUE_RATE, DT)
                tau_prev = tau_safe

                tau_dist = seg.pert_tau[k] if seg.excited_error else 0.0
                sim.data.ctrl[:N_JOINTS] = np.clip(tau_safe + tau_dist + g, -TAU_MAX, TAU_MAX)

                err_cur = float(np.max(np.abs(q_d - q)))
                if err_cur > max_err:
                    max_err = err_cur

                flange_pos = sim.data.site_xpos[sim.flange_site_id]
                min_z = min(min_z, float(flange_pos[2]))
                if sim.data.ncon > 0:
                    collisions += 1

                mujoco.mj_step(sim.model, sim.data)

                if k % render_every == 0:
                    viewer.sync()
                    target_wall = (k * DT) / max(speed, 0.05)
                    sleep_s = target_wall - (time.perf_counter() - t_wall_start)
                    if sleep_s > 0:
                        time.sleep(sleep_s)

            print(
                f"  ✓ Fin ID {seg.trajectory_id} | max|e|={max_err*1e3:.2f} mrad | "
                f"z_min={min_z:.3f} m | colisiones={collisions}"
            )

            seg_idx += 1
            if seg_idx >= len(segments):
                if loop:
                    seg_idx = loop_restart_idx
                else:
                    break


def main():
    parser = argparse.ArgumentParser(description="Visor 3D interactivo de MuJoCo para Franka Panda 1 kHz.")
    parser.add_argument("--mode", choices=["both", "poly7", "fourier"], default="both")
    parser.add_argument("--speed", type=float, default=1.0, help="Velocidad de reproducción (1.0 = tiempo real).")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--excited", action="store_true", help="Activar perturbaciones suaves de excitación de error.")
    parser.add_argument("--duration", type=float, default=40.0, help="Duración aproximada del lote de demo [s].")
    parser.add_argument("--once", action="store_true", help="Ejecutar una sola vez y cerrar al terminar.")
    parser.add_argument(
        "--random-init",
        action="store_true",
        help="Arrancar desde una postura inicial desconocida arbitraria y ejecutar homing automático.",
    )
    parser.add_argument(
        "--q-init",
        type=float,
        nargs=7,
        default=None,
        help="Postura inicial manual de 7 ángulos [rad] para probar validación y homing.",
    )
    parser.add_argument(
        "--arch",
        type=str,
        default="",
        help="ID de red QAT Integer-Only entrenada (ej. A5, A9) para verla controlar el brazo en lazo cerrado.",
    )
    parser.add_argument("--dry-run", action="store_true", help="Solo valida generación sin abrir ventana gráfica.")
    args = parser.parse_args()

    q_init = np.array(args.q_init, dtype=np.float64) if args.q_init is not None else None

    if args.dry_run:
        segs = build_demo_segments(
            args.mode,
            args.seed,
            args.excited,
            args.duration,
            close_loop=not args.once,
            q_init=q_init,
            random_init=args.random_init,
        )
        types = [s.traj_type for s in segs]
        print(f"Dry-run OK: {len(segs)} segmentos continuos ({sum(len(s.t)*DT for s in segs):.1f} s) | secuencia={types}")
        return

    run_interactive_viewer(
        mode=args.mode,
        speed=args.speed,
        seed=args.seed,
        excited=args.excited,
        duration=args.duration,
        loop=not args.once,
        q_init=q_init,
        random_init=args.random_init,
        arch_id=args.arch,
    )


if __name__ == "__main__":
    main()
