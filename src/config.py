"""Tuning parameters for a walking simulation.

Deliberately dependency-free (only `dataclasses` and `typing`): a config can
be built without importing Pinocchio or numpy, which is what lets the
visualisation-free entry points reuse it.
"""

from dataclasses import dataclass
from typing import Optional, Tuple


@dataclass(frozen=True)
class SimulationConfig:
    """One walking simulation's parameters.

    Frozen so a config can be shared between the footstep planner, the MPC and
    the IK replay without any of them being able to mutate it mid-run.
    """

    # --- MPC timing ---
    T_pred: float = 100e-3  # (s) Sampling time for prediction horizon
    T_control: float = 100e-3  # (s) Sampling time for control, ideal is 5e-3
    simulation_time: float = 10  # (s)
    prediction_time: float = 2  # (s) Time for prediction horizon

    # --- Physics ---
    g: float = 9.81
    com_height_offset: float = 0.746  # (m) added to the Pinocchio CoM height
    com_height: Optional[float] = None  # (m) if set, used instead of Pinocchio

    # --- Geometry ---
    foot_dimensions: Tuple[float, float] = (0.225, 0.1)  # length(x), width(y)
    spacing: Tuple[float, float] = (0.0, 0.1)  # lateral spacing between feet

    # --- Gait ---
    duration_double_init: float = 0.8  # (s) Double support at the beginning
    duration_step: float = 0.8  # (s) Duration of a step
    average_speed: Tuple[float, float] = (0.3, 0)
    stop_at: Tuple[float, float] = (8, 10)  # (s)

    # --- QP weights ---
    alpha: float = 1  # Weight for jerk
    beta: float = 1  # Weight for velocity
    gamma: float = 1  # Weight for zk_ref

    # --- Initial state, as (position, velocity, acceleration) ---
    xk_init: Tuple[float, float, float] = (0, 0, 0)
    yk_init: Tuple[float, float, float] = (0, 0, 0)

    # --- IK replay ---
    foot_clearance_dz: float = 0.15  # (m) Peak height of a swinging foot
    ik_frequency: float = 50.0  # (Hz) IK solves per step
