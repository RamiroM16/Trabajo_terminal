"""Simulador dinámico a 1 kHz del Franka Emika Panda en MuJoCo.

Implementa con fidelidad la arquitectura de control de Pipeline v3.0:
  - Ley maestra de Par Calculado sin gravedad:
        tau_maestro = M(q) * (ddq_d + Kp * (q_d - q) + Kd * (dq_d - dq)) + C(q, dq) * dq
  - En simulación MuJoCo se aplica a la planta `tau_safe + g(q)` (imitando la
    compensación interna de gravedad del firmware del Panda real), pero se
    registra en el dataset ÚNICAMENTE `tau_maestro` (sin gravedad).
  - Envoltorio obligatorio `limit_rate` idéntico a `franka::limitRate`
    (máximo 1000 Nm/s = 1.0 Nm por ciclo de 1 ms) y saturación física por eje.
  - Soporta también evaluar controladores arbitrarios (FP32, QAT INT8 o modelo
    bit-exact de FPGA) en lazo cerrado sobre las mismas trayectorias.
"""

from dataclasses import dataclass
from typing import Callable, Dict, Optional, Tuple
import mujoco
import numpy as np

from panda_config import (
    DT,
    KD_NOMINAL,
    KP_NOMINAL,
    MAX_TORQUE_RATE,
    MIN_FLANGE_Z,
    MIN_RADIAL_DIST,
    N_JOINTS,
    PANDA_TORQUE_XML,
    Q_MECH_MAX,
    Q_MECH_MIN,
    TAU_MAX,
)
from trajectory_generator import TrajectorySegment


def franka_limit_rate(
    tau_desired: np.ndarray,
    tau_prev: np.ndarray,
    max_rate: float = MAX_TORQUE_RATE,
    dt: float = DT,
) -> np.ndarray:
    """Equivalente exacto a franka::limitRate(franka::kMaxTorqueRate, ...)."""
    max_delta = max_rate * dt  # 1.0 Nm en 1 ms
    delta = np.clip(tau_desired - tau_prev, -max_delta, max_delta)
    return np.clip(tau_prev + delta, -TAU_MAX, TAU_MAX)


@dataclass
class SimulationRunResult:
    """Resultados y métricas de una trayectoria simulada a 1 kHz."""

    trajectory_id: int
    traj_type: str
    excited_error: bool
    n_steps: int
    # Matrices registradas (N, 7)
    q: np.ndarray
    dq: np.ndarray
    e: np.ndarray
    de: np.ndarray
    q_d: np.ndarray
    dq_d: np.ndarray
    ddq_d: np.ndarray
    tau_maestro: np.ndarray      # Target SIN gravedad (lo que aprende la red)
    tau_applied_sim: np.ndarray  # Par total aplicado a MuJoCo (con g(q))
    # Métricas de validación y seguridad
    rmse_per_joint: np.ndarray
    rmse_total_rad: float
    max_abs_err_rad: float
    max_torque_rate_nms: float
    min_flange_z: float
    min_flange_r: float
    collision_steps: int
    rate_clipped_steps: int


class PandaTorqueSimulator:
    """Simulador de control por par a 1 kHz para Franka Emika Panda en MuJoCo."""

    def __init__(self, xml_path: str = str(PANDA_TORQUE_XML)):
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.model.opt.timestep = DT
        self.data = mujoco.MjData(self.model)
        # MjData auxiliar exclusivo para separar g(q) sin alterar el estado principal
        self._data_g = mujoco.MjData(self.model)
        self._mass_buf = np.zeros((self.model.nv, self.model.nv), dtype=np.float64)
        self.flange_site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, "flange_site"
        )

    def reset(self, q0: np.ndarray, dq0: Optional[np.ndarray] = None) -> None:
        """Coloca el brazo en estado inicial (q0, dq0) sin velocidad residual."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[:N_JOINTS] = q0
        self.data.qvel[:N_JOINTS] = np.zeros(N_JOINTS) if dq0 is None else dq0
        self.data.ctrl[:N_JOINTS] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def get_dynamics(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Devuelve (M(q), C(q, dq)*dq, g(q)) exactos en el estado actual.

        En MuJoCo:
          - mj_fullM(model, data) entrega M(q) (7x7) incluyendo inercia de rotor (armature).
          - data.qfrc_bias = C(q, dq)*dq + g(q).
          - Evaluando qfrc_bias con qvel=0 en `_data_g` obtenemos g(q) puro.
          - Por resta exacta: C(q, dq)*dq = qfrc_bias - g(q).
        """
        if hasattr(self.data, "qM"):
            mujoco.mj_fullM(self.model, self._mass_buf, self.data.qM)
        else:
            mujoco.mj_fullM(self.model, self.data, self._mass_buf)
        M = self._mass_buf[:N_JOINTS, :N_JOINTS].copy()
        bias_total = self.data.qfrc_bias[:N_JOINTS].copy()

        self._data_g.qpos[:N_JOINTS] = self.data.qpos[:N_JOINTS]
        self._data_g.qvel[:N_JOINTS] = 0.0
        mujoco.mj_forward(self.model, self._data_g)
        g = self._data_g.qfrc_bias[:N_JOINTS].copy()

        coriolis = bias_total - g
        return M, coriolis, g

    def compute_master_torque(
        self,
        q: np.ndarray,
        dq: np.ndarray,
        q_d: np.ndarray,
        dq_d: np.ndarray,
        ddq_d: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Calcula tau_maestro (sin gravedad) y g(q) por separado."""
        M, coriolis, g = self.get_dynamics()
        e = q_d - q
        de = dq_d - dq
        a_cmd = ddq_d + kp * e + kd * de
        tau_maestro = M @ a_cmd + coriolis
        return tau_maestro, g

    def run_segment(
        self,
        segment: TrajectorySegment,
        controller_fn: Optional[
            Callable[[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray], np.ndarray]
        ] = None,
        kp_nominal: np.ndarray = KP_NOMINAL,
        kd_nominal: np.ndarray = KD_NOMINAL,
        apply_perturbation: bool = True,
        reset_state: bool = True,
        tau_prev_init: Optional[np.ndarray] = None,
    ) -> SimulationRunResult:
        """Ejecuta una trayectoria completa a 1 kHz en lazo cerrado.

        Si `reset_state=False`, continúa físicamente desde el estado actual del
        robot y desde `tau_prev_init` (sesión continua sin teletransporte, fiel
        a `robot.control()` en libfranka).
        """
        n_steps = len(segment.t)
        if reset_state:
            self.reset(segment.q_start)

        kp = kp_nominal * segment.kp_scale
        kd = kd_nominal * np.sqrt(segment.kp_scale)

        q_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
        dq_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
        e_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
        de_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
        tau_m_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)
        tau_sim_log = np.zeros((n_steps, N_JOINTS), dtype=np.float64)

        tau_prev = (
            np.zeros(N_JOINTS, dtype=np.float64)
            if tau_prev_init is None
            else tau_prev_init.copy()
        )
        max_rate_obs = 0.0
        min_z = float("inf")
        min_r = float("inf")
        collision_steps = 0
        rate_clipped_steps = 0

        for k in range(n_steps):
            q = self.data.qpos[:N_JOINTS].copy()
            dq = self.data.qvel[:N_JOINTS].copy()
            q_d = segment.q_d[k]
            dq_d = segment.dq_d[k]
            ddq_d = segment.ddq_d[k]

            e = q_d - q
            de = dq_d - dq

            # Siempre obtenemos g(q) del simulador para emular compensación interna del Panda
            if controller_fn is None:
                tau_raw, g = self.compute_master_torque(q, dq, q_d, dq_d, ddq_d, kp, kd)
            else:
                _, _, g = self.get_dynamics()
                tau_raw = np.asarray(controller_fn(q, dq, e, de, ddq_d), dtype=np.float64)

            # Límite estricto de derivada (franka::limitRate: 1000 Nm/s)
            tau_safe = franka_limit_rate(tau_raw, tau_prev, MAX_TORQUE_RATE, DT)
            if np.any(np.abs(tau_safe - np.clip(tau_raw, -TAU_MAX, TAU_MAX)) > 1e-9):
                rate_clipped_steps += 1

            rate_step = float(np.max(np.abs(tau_safe - tau_prev)) / DT)
            if rate_step > max_rate_obs:
                max_rate_obs = rate_step
            tau_prev = tau_safe

            # En simulación se suma g(q) a la planta; en el dataset se guarda SOLO tau_safe (sin g(q)).
            # Si hay excitación de error, la perturbación suave se suma al actuador (mismo mecanismo
            # replicable en libfranka físico: tau_enviado = tau_maestro + tau_dist), preservando
            # la etiqueta exacta tau_maestro sin sesgo.
            tau_dist = segment.pert_tau[k] if (apply_perturbation and segment.excited_error) else 0.0
            tau_sim = tau_safe + tau_dist + g
            self.data.ctrl[:N_JOINTS] = np.clip(tau_sim, -TAU_MAX, TAU_MAX)
            self.data.qfrc_applied[:N_JOINTS] = 0.0

            # Registrar estado y target antes de avanzar 1 ms
            q_log[k] = q
            dq_log[k] = dq
            e_log[k] = e
            de_log[k] = de
            tau_m_log[k] = tau_safe
            tau_sim_log[k] = self.data.ctrl[:N_JOINTS].copy()

            # Verificar seguridad cinemática y contactos en el paso actual
            flange_pos = self.data.site_xpos[self.flange_site_id]
            z_cur = float(flange_pos[2])
            r_cur = float(np.hypot(flange_pos[0], flange_pos[1]))
            if z_cur < min_z:
                min_z = z_cur
            if r_cur < min_r:
                min_r = r_cur
            if self.data.ncon > 0:
                collision_steps += 1

            mujoco.mj_step(self.model, self.data)

        rmse_per_joint = np.sqrt(np.mean(e_log ** 2, axis=0))
        rmse_total = float(np.sqrt(np.mean(e_log ** 2)))
        max_abs_err = float(np.max(np.abs(e_log)))

        return SimulationRunResult(
            trajectory_id=segment.trajectory_id,
            traj_type=segment.traj_type,
            excited_error=segment.excited_error,
            n_steps=n_steps,
            q=q_log,
            dq=dq_log,
            e=e_log,
            de=de_log,
            q_d=segment.q_d,
            dq_d=segment.dq_d,
            ddq_d=segment.ddq_d,
            tau_maestro=tau_m_log,
            tau_applied_sim=tau_sim_log,
            rmse_per_joint=rmse_per_joint,
            rmse_total_rad=rmse_total,
            max_abs_err_rad=max_abs_err,
            max_torque_rate_nms=max_rate_obs,
            min_flange_z=min_z,
            min_flange_r=min_r,
            collision_steps=collision_steps,
            rate_clipped_steps=rate_clipped_steps,
        )

    def run_continuous_campaign(
        self,
        segments,
        controller_fn: Optional[
            Callable[[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray], np.ndarray]
        ] = None,
        kp_nominal: np.ndarray = KP_NOMINAL,
        kd_nominal: np.ndarray = KD_NOMINAL,
        apply_perturbation: bool = True,
    ):
        """Ejecuta toda la campaña en una única sesión física continua sin reinicios."""
        if not segments:
            return []
        self.reset(segments[0].q_start)
        tau_prev = np.zeros(N_JOINTS, dtype=np.float64)
        results = []
        for seg in segments:
            res = self.run_segment(
                seg,
                controller_fn=controller_fn,
                kp_nominal=kp_nominal,
                kd_nominal=kd_nominal,
                apply_perturbation=apply_perturbation,
                reset_state=False,
                tau_prev_init=tau_prev,
            )
            tau_prev = res.tau_maestro[-1].copy()
            results.append(res)
        return results
