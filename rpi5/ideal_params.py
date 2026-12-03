"""Ideal plant for the logic tests of the firmware and the tools (L194 follow-up, Liam 03/12 at CODE: the logic
checks run on an IDEAL plant and keep their thresholds; the behaviour of the real plant gets its own recording tests).

Not part of the plant blob (plant_blob.FILES = plant_step, params): HIL and fwsim runs never import this.

ideal(p) changes, in place, only what the plant gained from the car measurements since 03/12:
  - lxy_eff 0.24 (the geometric lx + ly the firmware uses; real car 0.23363, XE_THAT b2), kinematics recomputed;
  - no low-duty knee and no dead zone by direction: motor_knee_u = motor_u0, motor_uz_pos = motor_uz_neg = 0,
    i.e. u_eff = max(|u| - u0, 0), the 'dc' model before 03/12 (plant part 2, feat/plant-chieu);
  - no floor load: floor_Tc = floor_b = 0 (feat/plant-truot-cheo 43b3a95).
  - the traction creep band of before 03/12: slip_omega_s 0.1, slip_nsub from the stability bound (None); params.py
    has 0.33 and 7 since 03/12 (L196, fitted on the floor logs).
  - four identical wheels (same_wheels, default True): every per-wheel motor array (K, R, u0, Tc, Ts, b, J, brake)
    set to the mean of the four, so straight driving has no wheel-to-wheel mismatch (no yaw, no zero mode).
Everything else (M, Iz, mu_hd, r, slip_omega_s, ground_model, IMU, encoder) is the default plant.
"""
import numpy as np

from params import MecanumParams

PER_WHEEL = ('motor_K', 'motor_R', 'motor_u0', 'motor_Tc', 'motor_Ts', 'motor_b', 'J_wheels',
             'motor_brake_B', 'motor_brake_c')


def ideal(p: MecanumParams, same_wheels: bool = True) -> MecanumParams:
    p.lxy_eff = 0.24
    if same_wheels:
        for k in PER_WHEEL:
            if getattr(p, k, None) is not None:
                setattr(p, k, np.full(4, float(np.mean(getattr(p, k)))))
    p.motor_knee_u = np.array(p.motor_u0, dtype=float).copy()
    p.motor_uz_pos = np.zeros(4)
    p.motor_uz_neg = np.zeros(4)
    p.floor_Tc = np.zeros(4)
    p.floor_b = np.zeros(4)
    p.slip_omega_s = 0.1
    p.slip_nsub = None
    p._compute_kinematics()
    return p


def ideal_params(same_wheels: bool = True) -> MecanumParams:
    return ideal(MecanumParams(), same_wheels)


class IdealParams(MecanumParams):
    """MecanumParams() that is already ideal (for monkeypatching fwsim.MecanumParams)."""
    def __init__(self):
        super().__init__()
        ideal(self)
