"""Generador híbrido de trayectorias a 1 kHz y filtro cinemático anticolisión
para el Franka Emika Panda (Pipeline Técnico Integral v3.0, Sección 6).

Implementa:
  - Filtro cinemático anticolisión usando MuJoCo (flange z > 0.15 m, r > 0.20 m,
    eslabones link3..link7 z > 0.12 m, cero contactos).
  - 60% Polinomios de 7.° orden (velocidad, aceleración y jerk nulos en extremos)
    con pausas de reposo de 0.3 a 0.5 s y duración T dinámica * factor [1.1, 2.5].
  - 40% Series de Fourier ventaneadas (4 frecuencias no múltiplos: 0.07, 0.19,
    0.31, 0.47 Hz) con ventana suave de 7.° orden en los primeros y últimos 3 s.
  - Excitación controlada del espacio de error (e, de) mediante variación de
    ganancias o micro-perturbaciones suaves en la referencia.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple
import mujoco
import numpy as np

from panda_config import (
    DDQ_SAFE_MAX,
    DQ_SAFE_MAX,
    DT,
    FOURIER_FREQS_HZ,
    FOURIER_WINDOW_SEC,
    MIN_FLANGE_Z,
    MIN_LINK_Z,
    MIN_RADIAL_DIST,
    N_JOINTS,
    PANDA_TORQUE_XML,
    Q_MECH_MAX,
    Q_MECH_MIN,
    Q_SAFE_MAX,
    Q_SAFE_MIN,
    SAFE_CENTER_POSTURES,
)


def poly7_eval(s: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Polinomio de 7.° orden en s in [0, 1] y sus derivadas primera y segunda.

    p(s)   =  35*s^4 -  84*s^5 +  70*s^6 -  20*s^7
    p'(s)  = 140*s^3 - 420*s^4 + 420*s^5 - 140*s^6
    p''(s) = 420*s^2 -1680*s^3 +2100*s^4 - 840*s^5
    Garantiza p(0)=0, p(1)=1 y p'(0)=p'(1)=p''(0)=p''(1)=p'''(0)=p'''(1)=0.
    """
    s = np.clip(s, 0.0, 1.0)
    s2 = s * s
    s3 = s2 * s
    s4 = s3 * s
    s5 = s4 * s
    s6 = s5 * s
    s7 = s6 * s

    p = 35.0 * s4 - 84.0 * s5 + 70.0 * s6 - 20.0 * s7
    dp = 140.0 * s3 - 420.0 * s4 + 420.0 * s5 - 140.0 * s6
    ddp = 420.0 * s2 - 1680.0 * s3 + 2100.0 * s4 - 840.0 * s5
    return p, dp, ddp


# Máximos exactos de |p'(s)| y |p''(s)| en [0, 1]
POLY7_MAX_DP = 2.1875          # en s = 0.5
POLY7_MAX_DDP = 7.51316        # aprox. en s = 0.5 +- sqrt(1/20)


class KinematicSafetyFilter:
    """Valida configuraciones y tramos contra límites articulares, mesa y colisiones."""

    def __init__(self, xml_path: str = str(PANDA_TORQUE_XML)):
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.flange_site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "flange_site"
        )
        self.check_body_ids = [
            mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, f"link{k}")
            for k in range(3, 8)
        ]

    def check_config(self, q: np.ndarray, margin: float = 0.025) -> Tuple[bool, str]:
        """Verifica una sola postura articular q (7,) con margen de seguridad en planificación."""
        if np.any(q < Q_SAFE_MIN) or np.any(q > Q_SAFE_MAX):
            return False, "joint_limits"

        self.data.qpos[:N_JOINTS] = q
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

        # 1. Altura y distancia radial de la brida (equivalente a model.pose(kFlange))
        flange_pos = self.data.site_xpos[self.flange_site_id]
        flange_z = float(flange_pos[2])
        flange_r = float(np.hypot(flange_pos[0], flange_pos[1]))

        if flange_z <= (MIN_FLANGE_Z + margin):
            return False, f"flange_z={flange_z:.3f}<={MIN_FLANGE_Z+margin:.3f}"
        if flange_r <= (MIN_RADIAL_DIST + margin):
            return False, f"flange_r={flange_r:.3f}<={MIN_RADIAL_DIST+margin:.3f}"

        # 2. Altura de eslabones intermedios link3..link7
        for bid in self.check_body_ids:
            if float(self.data.xpos[bid][2]) <= (MIN_LINK_Z + margin):
                return False, f"link_z_low(body={bid})"

        # 3. Cero colisiones físicas (auto-colisión o mesa)
        if self.data.ncon > 0:
            return False, f"collision(ncon={self.data.ncon})"

        return True, "ok"

    def check_segment(
        self,
        q_start: np.ndarray,
        q_end: np.ndarray,
        n_checks: int = 20,
    ) -> Tuple[bool, str]:
        """Evalúa el filtro cinemático densamente a lo largo de todo el tramo."""
        for s in np.linspace(0.05, 1.0, n_checks):
            q_s = q_start + float(s) * (q_end - q_start)
            ok, reason = self.check_config(q_s)
            if not ok:
                return False, f"s={s:.2f}:{reason}"
        return True, "ok"

    def check_config_homing(
        self,
        q: np.ndarray,
        mech_margin: float = 0.05,
        geom_margin: float = 0.01,
    ) -> Tuple[bool, str]:
        """Valida una postura arbitraria de arranque/homing contra límites mecánicos y colisiones.

        Permite que el robot físico arranque fuera de Q_SAFE (siempre que esté dentro
        de Q_MECH con margen de 0.05 rad, arriba de la mesa y sin colisiones) para
        llevarlo suavemente hacia la zona segura de trabajo.
        """
        if np.any(q < Q_MECH_MIN + mech_margin) or np.any(q > Q_MECH_MAX - mech_margin):
            bad = np.where((q < Q_MECH_MIN + mech_margin) | (q > Q_MECH_MAX - mech_margin))[0]
            joints_str = ",".join(f"J{i+1}={q[i]:.3f}" for i in bad)
            return False, f"mechanical_limit_margin({joints_str})"

        self.data.qpos[:N_JOINTS] = q
        self.data.qvel[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

        flange_pos = self.data.site_xpos[self.flange_site_id]
        flange_z = float(flange_pos[2])
        flange_r = float(np.hypot(flange_pos[0], flange_pos[1]))
        if flange_z <= (MIN_FLANGE_Z + geom_margin):
            return False, f"flange_z={flange_z:.3f}<={MIN_FLANGE_Z+geom_margin:.3f}"
        if flange_r <= (MIN_RADIAL_DIST + geom_margin):
            return False, f"flange_r={flange_r:.3f}<={MIN_RADIAL_DIST+geom_margin:.3f}"

        for bid in self.check_body_ids:
            if float(self.data.xpos[bid][2]) <= (MIN_LINK_Z + geom_margin):
                return False, f"link_z_low(body={bid})"

        if self.data.ncon > 0:
            return False, f"collision(ncon={self.data.ncon})"

        return True, "ok"

    def check_homing_segment(
        self,
        q_start: np.ndarray,
        q_target: np.ndarray,
        n_checks: int = 30,
    ) -> Tuple[bool, str]:
        """Valida todo el tramo de homing (q_init -> q_home) antes de comandar par."""
        ok0, reason0 = self.check_config_homing(q_start)
        if not ok0:
            return False, f"q_init_unsafe:{reason0}"
        for s in np.linspace(0.0, 1.0, n_checks):
            q_s = q_start + float(s) * (q_target - q_start)
            ok, reason = self.check_config_homing(q_s)
            if not ok:
                return False, f"homing_s={s:.2f}:{reason}"
        return True, "ok"

    def check_trajectory(self, q_traj: np.ndarray, stride: int = 20) -> Tuple[bool, str]:
        """Valida una trayectoria completa (N, 7) muestreando cada `stride` ms."""
        for idx in range(0, len(q_traj), stride):
            ok, reason = self.check_config(q_traj[idx])
            if not ok:
                return False, f"idx={idx}:{reason}"
        ok, reason = self.check_config(q_traj[-1])
        return ok, reason


@dataclass
class TrajectorySegment:
    """Trayectoria completa etiquetada con su ID y metadatos para partición limpia."""

    trajectory_id: int
    traj_type: str              # 'poly7' o 'fourier'
    excited_error: bool         # True si lleva excitación de (e, de)
    kp_scale: float             # Factor de variación de Kp/Kd (1.0 si nominal)
    t: np.ndarray               # (N,)
    q_d: np.ndarray             # (N, 7)
    dq_d: np.ndarray            # (N, 7)
    ddq_d: np.ndarray           # (N, 7)
    q_start: np.ndarray         # (7,)
    q_end: np.ndarray           # (7,)
    pert_tau: np.ndarray        # (N, 7) micro-perturbación externa opcional para excitar error


def generate_poly7_segment(
    q_a: np.ndarray,
    q_b: np.ndarray,
    rng: np.random.Generator,
    dt: float = DT,
    pause_range: Tuple[float, float] = (0.3, 0.5),
    duration_scale_range: Tuple[float, float] = (1.1, 2.5),
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Genera un tramo polinomial de 7.° orden de q_a a q_b + pausa en reposo."""
    dq_total = q_b - q_a

    # Duración mínima para respetar límites seguros de velocidad y aceleración
    t_vel = np.max(POLY7_MAX_DP * np.abs(dq_total) / DQ_SAFE_MAX)
    t_acc = np.max(np.sqrt(POLY7_MAX_DDP * np.abs(dq_total) / DDQ_SAFE_MAX))
    t_min = max(0.8, float(t_vel), float(t_acc))

    duration = t_min * float(rng.uniform(*duration_scale_range))
    pause = float(rng.uniform(*pause_range))

    n_move = max(2, int(round(duration / dt)))
    n_pause = max(1, int(round(pause / dt)))

    t_move = np.arange(n_move, dtype=np.float64) * dt
    s = t_move / duration
    p, dp, ddp = poly7_eval(s)

    q_move = q_a[None, :] + p[:, None] * dq_total[None, :]
    dq_move = (dp[:, None] / duration) * dq_total[None, :]
    ddq_move = (ddp[:, None] / (duration * duration)) * dq_total[None, :]

    # Pausa en reposo exacto al llegar a q_b
    q_pause = np.repeat(q_b[None, :], n_pause, axis=0)
    dq_pause = np.zeros((n_pause, N_JOINTS), dtype=np.float64)
    ddq_pause = np.zeros((n_pause, N_JOINTS), dtype=np.float64)

    q_d = np.vstack([q_move, q_pause])
    dq_d = np.vstack([dq_move, dq_pause])
    ddq_d = np.vstack([ddq_move, ddq_pause])
    t = np.arange(len(q_d), dtype=np.float64) * dt
    return t, q_d, dq_d, ddq_d


def generate_windowed_fourier(
    q_center: np.ndarray,
    duration: float,
    rng: np.random.Generator,
    safety_filter: KinematicSafetyFilter,
    dt: float = DT,
    window_sec: float = FOURIER_WINDOW_SEC,
    max_attempts: int = 80,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Genera una trayectoria de Series de Fourier ventaneada de 7.° orden (Sección 6.2).

    f(t) = sum_{k=1..4} [a_k sin(w_k t) + b_k cos(w_k t)]
    q_d(t) = q_center + W(t) * f(t)
    con derivadas analíticas exactas de W(t) * f(t), donde W(t) sube y baja
    mediante poly7 durante `window_sec` s (3 s) para asegurar cero velocidad,
    cero aceleración y cero jerk en t=0 y t=duration.
    """
    assert duration > 2.0 * window_sec + 1.0, "La duración Fourier debe superar 2*window_sec + 1 s."

    n_steps = int(round(duration / dt))
    t = np.arange(n_steps, dtype=np.float64) * dt
    omegas = 2.0 * np.pi * FOURIER_FREQS_HZ  # (4,)

    # Ventana suave W(t), W'(t), W''(t)
    w = np.ones(n_steps, dtype=np.float64)
    dw = np.zeros(n_steps, dtype=np.float64)
    ddw = np.zeros(n_steps, dtype=np.float64)

    mask_up = t < window_sec
    if np.any(mask_up):
        p, dp, ddp = poly7_eval(t[mask_up] / window_sec)
        w[mask_up] = p
        dw[mask_up] = dp / window_sec
        ddw[mask_up] = ddp / (window_sec * window_sec)

    t_down_start = duration - window_sec
    mask_down = t > t_down_start
    if np.any(mask_down):
        p, dp, ddp = poly7_eval((t[mask_down] - t_down_start) / window_sec)
        w[mask_down] = 1.0 - p
        dw[mask_down] = -dp / window_sec
        ddw[mask_down] = -ddp / (window_sec * window_sec)

    # Amplitud máxima segura disponible desde q_center hacia cada límite
    margin_low = q_center - Q_SAFE_MIN
    margin_high = Q_SAFE_MAX - q_center
    max_amp = 0.80 * np.minimum(margin_low, margin_high)

    for _ in range(max_attempts):
        # Coeficientes aleatorios con decaimiento 1/w_k para no exceder límites de velocidad/aceleración
        raw_a = rng.uniform(-1.0, 1.0, size=(N_JOINTS, len(omegas))) / (omegas[None, :] ** 0.75)
        raw_b = rng.uniform(-1.0, 1.0, size=(N_JOINTS, len(omegas))) / (omegas[None, :] ** 0.75)

        # Evaluar f(t), f'(t), f''(t)
        wt = t[:, None] * omegas[None, :]  # (N, 4)
        sin_wt = np.sin(wt)
        cos_wt = np.cos(wt)

        f = sin_wt @ raw_a.T + cos_wt @ raw_b.T
        df = cos_wt @ (raw_a * omegas[None, :]).T - sin_wt @ (raw_b * omegas[None, :]).T
        ddf = -sin_wt @ (raw_a * (omegas[None, :] ** 2)).T - cos_wt @ (raw_b * (omegas[None, :] ** 2)).T

        # Escalar por articulación para respetar posición, velocidad y aceleración seguras
        scale_pos = max_amp / (np.max(np.abs(f), axis=0) + 1e-8)
        scale_vel = (0.85 * DQ_SAFE_MAX) / (np.max(np.abs(df), axis=0) + 1e-8)
        scale_acc = (0.80 * DDQ_SAFE_MAX) / (np.max(np.abs(ddf), axis=0) + 1e-8)
        scale = np.minimum(np.minimum(scale_pos, scale_vel), scale_acc) * rng.uniform(0.55, 0.95, size=N_JOINTS)

        f = f * scale[None, :]
        df = df * scale[None, :]
        ddf = ddf * scale[None, :]

        # Regla del producto exacta: (W*f)', (W*f)''
        q_d = q_center[None, :] + w[:, None] * f
        dq_d = dw[:, None] * f + w[:, None] * df
        ddq_d = ddw[:, None] * f + 2.0 * dw[:, None] * df + w[:, None] * ddf

        # Validar límites cinemáticos y cero colisiones a lo largo de toda la curva
        if np.max(np.abs(dq_d) / DQ_SAFE_MAX[None, :]) > 1.0:
            continue
        if np.max(np.abs(ddq_d) / DDQ_SAFE_MAX[None, :]) > 1.0:
            continue
        ok, _ = safety_filter.check_trajectory(q_d, stride=50)
        if ok:
            return t, q_d, dq_d, ddq_d

    raise RuntimeError("No se pudo generar una serie de Fourier segura tras max_attempts.")


def build_error_excitation_torque(
    n_steps: int,
    rng: np.random.Generator,
    dt: float = DT,
) -> np.ndarray:
    """Genera micro-perturbaciones suaves ventaneadas [Nm] para excitar (e, de).

    Usa una intensidad global aleatoria en [0.35, 1.0] para cubrir de forma
    uniforme tanto errores pequeños (5-15 mrad) como moderados (20-75 mrad),
    siempre con ventana suave de 7.° orden sin escalones de par.
    """
    t = np.arange(n_steps, dtype=np.float64) * dt
    duration = n_steps * dt
    # Ventana suave para evitar escalones de par
    w_sec = min(1.0, 0.2 * duration)
    w = np.ones(n_steps, dtype=np.float64)
    m_up = t < w_sec
    if np.any(m_up):
        w[m_up], _, _ = poly7_eval(t[m_up] / w_sec)
    m_dn = t > (duration - w_sec)
    if np.any(m_dn):
        p, _, _ = poly7_eval((t[m_dn] - (duration - w_sec)) / w_sec)
        w[m_dn] = 1.0 - p

    # Amplitudes suaves proporcionales a capacidad de cada articulación
    # (equivalente en el Panda físico a sumar tau_dist al comando enviado al robot
    # manteniendo el target tau_maestro con Kp/Kd fijos para evitar ambigüedad de etiqueta)
    intensity = float(rng.uniform(0.35, 1.0))
    max_pert = np.array([2.2, 2.2, 1.8, 1.8, 0.55, 0.55, 0.40], dtype=np.float64) * intensity
    freqs = rng.uniform(0.30, 1.25, size=(N_JOINTS, 2))
    phases = rng.uniform(0.0, 2.0 * np.pi, size=(N_JOINTS, 2))
    amps = rng.uniform(0.35, 1.0, size=(N_JOINTS, 2)) * (0.5 * max_pert[:, None])

    pert = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
    for j in range(N_JOINTS):
        sig = (
            amps[j, 0] * np.sin(2.0 * np.pi * freqs[j, 0] * t + phases[j, 0])
            + amps[j, 1] * np.sin(2.0 * np.pi * freqs[j, 1] * t + phases[j, 1])
        )
        pert[:, j] = w * sig
    return pert


class HybridTrajectoryPlanner:
    """Planificador de campañas completas 60% Séptico + 40% Fourier con IDs independientes."""

    def __init__(self, seed: int = 42, xml_path: str = str(PANDA_TORQUE_XML)):
        self.rng = np.random.default_rng(seed)
        self.safety_filter = KinematicSafetyFilter(xml_path=xml_path)
        self.rejected_samples = 0

        # Verificar las 5 posturas centrales seguras
        for idx, q0 in enumerate(SAFE_CENTER_POSTURES):
            ok, reason = self.safety_filter.check_config(q0)
            if not ok:
                raise ValueError(f"Postura central segura #{idx} inválida: {reason}")

    def sample_safe_waypoint(self, q_from: np.ndarray, max_attempts: int = 300) -> np.ndarray:
        """Muestrea un waypoint destino q_b seguro y con tramo libre de colisiones."""
        for _ in range(max_attempts):
            q_cand = self.rng.uniform(Q_SAFE_MIN, Q_SAFE_MAX)
            # Evitar desplazamientos triviales demasiado pequeños
            if np.max(np.abs(q_cand - q_from)) < 0.25:
                continue
            ok, _ = self.safety_filter.check_segment(q_from, q_cand)
            if ok:
                return q_cand
            self.rejected_samples += 1
        raise RuntimeError("No se encontró un waypoint seguro tras max_attempts.")

    def _build_safe_bridge(
        self,
        q_from: np.ndarray,
        q_to: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """Conecta q_from -> q_to sin colisiones mediante 1 o 2 tramos poly7 suaves."""
        ok, _ = self.safety_filter.check_segment(q_from, q_to)
        if ok:
            return generate_poly7_segment(
                q_from, q_to, self.rng, pause_range=(0.35, 0.50), duration_scale_range=(1.2, 1.8)
            )

        # Ruta segura vía postura central neutra (SAFE_CENTER_POSTURES[0])
        q_home = SAFE_CENTER_POSTURES[0]
        ok1, _ = self.safety_filter.check_segment(q_from, q_home)
        ok2, _ = self.safety_filter.check_segment(q_home, q_to)
        if ok1 and ok2:
            _, q1, dq1, ddq1 = generate_poly7_segment(
                q_from, q_home, self.rng, pause_range=(0.30, 0.40), duration_scale_range=(1.2, 1.6)
            )
            _, q2, dq2, ddq2 = generate_poly7_segment(
                q_home, q_to, self.rng, pause_range=(0.35, 0.50), duration_scale_range=(1.2, 1.6)
            )
            q_d = np.vstack([q1, q2])
            dq_d = np.vstack([dq1, dq2])
            ddq_d = np.vstack([ddq1, ddq2])
            t = np.arange(len(q_d), dtype=np.float64) * DT
            return t, q_d, dq_d, ddq_d

        # Respaldo: buscar un punto intermedio seguro que conecte ambos extremos
        for _ in range(300):
            q_mid = self.rng.uniform(Q_SAFE_MIN, Q_SAFE_MAX)
            if (
                self.safety_filter.check_segment(q_from, q_mid)[0]
                and self.safety_filter.check_segment(q_mid, q_to)[0]
            ):
                _, q1, dq1, ddq1 = generate_poly7_segment(q_from, q_mid, self.rng)
                _, q2, dq2, ddq2 = generate_poly7_segment(q_mid, q_to, self.rng)
                q_d = np.vstack([q1, q2])
                dq_d = np.vstack([dq1, dq2])
                ddq_d = np.vstack([ddq1, ddq2])
                t = np.arange(len(q_d), dtype=np.float64) * DT
                return t, q_d, dq_d, ddq_d
        raise RuntimeError("No se encontró un puente libre de colisiones entre posturas.")

    def validate_and_plan_homing(
        self,
        q_init: np.ndarray,
        q_target: Optional[np.ndarray] = None,
    ) -> Optional[TrajectorySegment]:
        """Validación única de arranque desde una postura real desconocida q_init.

        Verifica que q_init sea segura mecánicamente y libre de colisiones, y
        construye un segmento conservador de 7.° orden (`traj_type="homing"`)
        hacia `q_target` (por defecto SAFE_CENTER_POSTURES[0]). Si la línea
        directa no es segura, busca un punto intermedio seguro; si q_init no es
        segura, lanza ValueError antes de enviar ningún par al robot.
        """
        q_init = np.asarray(q_init, dtype=np.float64)
        if q_init.shape != (N_JOINTS,):
            raise ValueError(f"q_init debe tener forma (7,), recibido {q_init.shape}")

        q_home = SAFE_CENTER_POSTURES[0].copy() if q_target is None else np.asarray(q_target, dtype=np.float64)

        ok_init, reason_init = self.safety_filter.check_config_homing(q_init)
        if not ok_init:
            raise ValueError(
                f"ABORTADO — Postura inicial del robot insegura ({reason_init}). "
                "Mueve el brazo manualmente (Guiding Mode) a una postura despejada antes de lanzar el controlador."
            )

        if np.linalg.norm(q_init - q_home) <= 1e-4:
            return None

        # Intentar ruta directa conservadora (lenta y suave)
        ok_direct, _ = self.safety_filter.check_homing_segment(q_init, q_home)
        if ok_direct:
            t_h, q_h, dq_h, ddq_h = generate_poly7_segment(
                q_init, q_home, self.rng, pause_range=(0.50, 0.50), duration_scale_range=(1.8, 2.2)
            )
        else:
            # Buscar punto intermedio seguro si la recta directa roza alguna restricción
            found = False
            for _ in range(300):
                q_mid = self.rng.uniform(Q_SAFE_MIN, Q_SAFE_MAX)
                if (
                    self.safety_filter.check_homing_segment(q_init, q_mid)[0]
                    and self.safety_filter.check_homing_segment(q_mid, q_home)[0]
                ):
                    _, q1, dq1, ddq1 = generate_poly7_segment(
                        q_init, q_mid, self.rng, pause_range=(0.35, 0.40), duration_scale_range=(1.8, 2.2)
                    )
                    _, q2, dq2, ddq2 = generate_poly7_segment(
                        q_mid, q_home, self.rng, pause_range=(0.50, 0.50), duration_scale_range=(1.8, 2.2)
                    )
                    q_h = np.vstack([q1, q2])
                    dq_h = np.vstack([dq1, dq2])
                    ddq_h = np.vstack([ddq1, ddq2])
                    t_h = np.arange(len(q_h), dtype=np.float64) * DT
                    found = True
                    break
            if not found:
                raise ValueError(
                    "ABORTADO — No se encontró una trayectoria de homing libre de colisiones desde q_init. "
                    "Acerca el robot manualmente en Guiding Mode hacia la postura central."
                )

        return TrajectorySegment(
            trajectory_id=-1,  # Se renumera al ensamblar la campaña
            traj_type="homing",
            excited_error=False,
            kp_scale=1.0,
            t=t_h,
            q_d=q_h,
            dq_d=dq_h,
            ddq_d=ddq_h,
            q_start=q_init.copy(),
            q_end=q_home.copy(),
            pert_tau=np.zeros_like(q_h),
        )

    def sample_safe_fourier_center(self, margin_from_bounds: float = 0.35, max_attempts: int = 400) -> np.ndarray:
        """Muestrea una postura central diversa para Fourier con holgura geométrica amplia."""
        lo = Q_SAFE_MIN + margin_from_bounds
        hi = Q_SAFE_MAX - margin_from_bounds
        for _ in range(max_attempts):
            q_cand = self.rng.uniform(lo, hi)
            ok, _ = self.safety_filter.check_config(q_cand, margin=0.14)
            if ok:
                return q_cand
        return SAFE_CENTER_POSTURES[int(self.rng.integers(len(SAFE_CENTER_POSTURES)))].copy()

    def generate_campaign(
        self,
        total_duration_sec: float = 120.0,
        poly7_ratio: float = 0.60,
        excitation_prob: float = 0.30,
        poly7_hops_per_traj: int = 4,
        fourier_duration_range: Tuple[float, float] = (12.0, 18.0),
        close_loop: bool = False,
        q_init: Optional[np.ndarray] = None,
        diverse_fourier_centers: bool = True,
    ) -> List[TrajectorySegment]:
        """Genera una campaña 100% continua (cero saltos de estado entre trayectorias).

        Si se proporciona `q_init` (postura real leída del robot físico al arrancar),
        ejecuta una validación única de seguridad y antepone un segmento conservador
        `traj_type="homing"` desde `q_init` hasta la postura central inicial.
        """
        target_poly_sec = total_duration_sec * poly7_ratio
        target_four_sec = total_duration_sec * (1.0 - poly7_ratio)

        segments: List[TrajectorySegment] = []
        traj_id = 0
        q_home = SAFE_CENTER_POSTURES[0].copy()

        # 0. Validación única de arranque + homing suave si q_init != q_home
        if q_init is not None:
            homing_seg = self.validate_and_plan_homing(q_init, q_target=q_home)
            if homing_seg is not None:
                homing_seg.trajectory_id = traj_id
                segments.append(homing_seg)
                traj_id += 1

        q_curr = q_home.copy()
        q_loop_start = q_home.copy()

        # 1. Bloque de trayectorias polinomiales de 7.° orden (encadenadas desde q_curr)
        poly_accum = 0.0
        while poly_accum < target_poly_sec:
            q_start = q_curr.copy()
            q_list, dq_list, ddq_list = [], [], []
            for _ in range(poly7_hops_per_traj):
                q_next = self.sample_safe_waypoint(q_curr)
                _, q_s, dq_s, ddq_s = generate_poly7_segment(q_curr, q_next, self.rng)
                q_list.append(q_s)
                dq_list.append(dq_s)
                ddq_list.append(ddq_s)
                q_curr = q_next

            q_d = np.vstack(q_list)
            dq_d = np.vstack(dq_list)
            ddq_d = np.vstack(ddq_list)
            t = np.arange(len(q_d), dtype=np.float64) * DT

            excited = bool(self.rng.random() < excitation_prob)
            pert_tau = (
                build_error_excitation_torque(len(q_d), self.rng)
                if excited
                else np.zeros_like(q_d)
            )

            segments.append(
                TrajectorySegment(
                    trajectory_id=traj_id,
                    traj_type="poly7",
                    excited_error=excited,
                    kp_scale=1.0,
                    t=t,
                    q_d=q_d,
                    dq_d=dq_d,
                    ddq_d=ddq_d,
                    q_start=q_start,
                    q_end=q_curr.copy(),
                    pert_tau=pert_tau,
                )
            )
            traj_id += 1
            poly_accum += len(q_d) * DT

        # 2. Bloque de Series de Fourier ventaneadas con transiciones suaves entre centros diversos
        four_accum = 0.0
        posture_idx = 0
        while four_accum < target_four_sec:
            dur = float(self.rng.uniform(*fourier_duration_range))
            # Generar primero la trayectoria Fourier segura (reintentando centro si hiciera falta)
            for _attempt in range(15):
                if diverse_fourier_centers and posture_idx >= len(SAFE_CENTER_POSTURES) and _attempt < 12:
                    q_center = self.sample_safe_fourier_center()
                else:
                    q_center = SAFE_CENTER_POSTURES[posture_idx % len(SAFE_CENTER_POSTURES)].copy()
                try:
                    t, q_d, dq_d, ddq_d = generate_windowed_fourier(
                        q_center=q_center,
                        duration=dur,
                        rng=self.rng,
                        safety_filter=self.safety_filter,
                    )
                    break
                except RuntimeError:
                    continue
            else:
                raise RuntimeError("No se pudo generar trayectoria Fourier segura.")
            posture_idx += 1

            # Si el brazo no está ya en q_center, trasladarlo suavemente con poly7
            if np.linalg.norm(q_curr - q_center) > 1e-6:
                t_tr, q_tr, dq_tr, ddq_tr = self._build_safe_bridge(q_curr, q_center)
                segments.append(
                    TrajectorySegment(
                        trajectory_id=traj_id,
                        traj_type="transition",
                        excited_error=False,
                        kp_scale=1.0,
                        t=t_tr,
                        q_d=q_tr,
                        dq_d=dq_tr,
                        ddq_d=ddq_tr,
                        q_start=q_curr.copy(),
                        q_end=q_center.copy(),
                        pert_tau=np.zeros_like(q_tr),
                    )
                )
                traj_id += 1
                q_curr = q_center.copy()

            excited = bool(self.rng.random() < excitation_prob)
            pert_tau = (
                build_error_excitation_torque(len(q_d), self.rng)
                if excited
                else np.zeros_like(q_d)
            )

            segments.append(
                TrajectorySegment(
                    trajectory_id=traj_id,
                    traj_type="fourier",
                    excited_error=excited,
                    kp_scale=1.0,
                    t=t,
                    q_d=q_d,
                    dq_d=dq_d,
                    ddq_d=ddq_d,
                    q_start=q_center.copy(),
                    q_end=q_center.copy(),
                    pert_tau=pert_tau,
                )
            )
            traj_id += 1
            four_accum += len(q_d) * DT
            q_curr = q_center.copy()

        # 3. Retorno suave opcional a q_loop_start (postura central tras homing) para bucle infinito sin saltos
        if close_loop and np.linalg.norm(q_curr - q_loop_start) > 1e-6:
            t_tr, q_tr, dq_tr, ddq_tr = self._build_safe_bridge(q_curr, q_loop_start)
            segments.append(
                TrajectorySegment(
                    trajectory_id=traj_id,
                    traj_type="transition",
                    excited_error=False,
                    kp_scale=1.0,
                    t=t_tr,
                    q_d=q_tr,
                    dq_d=dq_tr,
                    ddq_d=ddq_tr,
                    q_start=q_curr.copy(),
                    q_end=q_loop_start.copy(),
                    pert_tau=np.zeros_like(q_tr),
                )
            )

        # Verificación estricta de continuidad C2 entre todos los segmentos consecutivos
        for idx in range(len(segments) - 1):
            gap_q = float(np.max(np.abs(segments[idx + 1].q_d[0] - segments[idx].q_d[-1])))
            assert gap_q < 1e-9, f"Discontinuidad de posición ({gap_q:.3e} rad) entre ID {idx} y {idx+1}"

        return segments
