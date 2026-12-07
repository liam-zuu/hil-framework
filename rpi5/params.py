"""
HIL Mecanum AGV Parameters — Python port of params_mecanum.m (M5.2 / M6)

Single source of truth for all physical and simulation constants.
Import PARAMS singleton or instantiate MecanumParams() directly.

Usage:
    from params import PARAMS
    dt = 0.001
    tau_max = PARAMS.tau_max
"""
import numpy as np
from dataclasses import dataclass, field


# ── Sub-configs (nested structs) ─────────────────────────────────────────

@dataclass
class SpiParams:
    tau_range:    float       = 1.0          # full-scale torque ±[N·m]
    float_bits:   int         = 16
    # Per-state full-scale range — must match MATLAB params.spi.state_ranges
    # [x, y, θ, vx, vy, wz, ω1, ω2, ω3, ω4]
    state_ranges: np.ndarray  = field(
        default_factory=lambda: np.array(
            [5.0, 5.0, np.pi, 3.0, 3.0, 10.0, 40.0, 40.0, 40.0, 40.0]
        )
    )


@dataclass
class SlipParams:
    enabled:           bool  = False
    mu_static:         float = 0.8     # dry concrete
    mu_kinetic:        float = 0.5     # ≈ 63% of static
    prob_spontaneous:  float = 0.002   # per wheel per step
    noise_sigma:       float = 0.15    # kinetic friction variation σ
    detect_threshold:  float = 0.15    # slip ratio detection threshold
    imu_wz_threshold:  float = 0.5     # IMU yaw rate mismatch [rad/s]


@dataclass
class DisturbanceParams:
    enabled:    bool  = False
    type:       str   = 'none'   # 'step'|'ramp'|'random'|'combined'
    magnitude:  float = 0.05     # [N·m]
    start_time: float = 3.0      # [s]
    ramp_rate:  float = 0.02     # [N·m/s]
    random_sigma: float = 0.03   # [N·m]


# ── Main parameter class ──────────────────────────────────────────────────

class MecanumParams:
    """
    All parameters for the Mecanum AGV HIL simulation.

    Derived matrices (H_fwd, H_inv, M_eff, M_eff_inv) are computed
    once from the physical constants in __init__.  If you update r,
    lx, ly, M, Iz, or J_w, call _compute_kinematics() again.
    """

    def __init__(self):
        # ── Physical parameters ──────────────────────────────────────────
        self.r         = 0.0485    # wheel radius [m] [Liam confirmed 07/11/2026, CODE session]
        self.lx        = 0.12     # longitudinal half-distance [m] [Liam confirmed 07/11/2026, CODE session]
        self.ly        = 0.12     # lateral half-distance [m] [Liam confirmed 07/11/2026, CODE session]
        # Effective lx + ly of the yaw kinematics (H_inv, H_fwd) of the plant; Iz still from lx, ly and the
        # firmware keeps 0.24 (AGV kinematics.c). [measured: 0.24 x (1 + mean s_enc), s_enc = encoder vs
        # camera yaw scale -0.027307 / -0.027525 / -0.026203 / -0.025144, 05_DATA/results/XE_THAT/
        # 2026-11-21_run01/b2_tong_hop.csv (03_CODE/docs/2026-11-21_Phan_tich_xe_that_yaw_IMU_truot_cheo_v1.md
        # section 2); Liam 03/12 at THESIS "Gop theo cach CODE (Recommended)"; before 03/12: lx + ly = 0.24]
        self.lxy_eff   = 0.23363
        self.M        = 4.12     # total mass [kg] [measured: car with battery 4120 g, Liam 09/11/2026, CODE session]
        # yaw inertia [kg·m²] [calculated: uniform rectangular body 2lx x 2ly, (1/12) M ((2lx)^2 + (2ly)^2)];
        # = 0.039552 at M = 4.12 (0.0384 at the old M = 4.0). Computed from M here at construction only:
        # update_physical(M=...) does not recompute it (no caller changes M, checked 09/11).
        self.Iz        = (1.0 / 12.0) * self.M * ((2 * self.lx) ** 2 + (2 * self.ly) ** 2)
        self.J_w       = 0.00247  # wheel inertia [kg·m²]
        self.b_w       = 0.002    # viscous friction [N·m·s/rad]
        self.tau_max   = 0.5      # max torque per wheel [N·m]
        self.omega_max = 34.56    # max wheel speed [rad/s]
        # Motor wiring polarity per wheel [FL, FR, RL, RR]: sign of the real wheel
        # rotation for a positive command (duty as H7 reads it: rpwm - lpwm).
        # S01 run01 (05_DATA/results/S01/2026-10-20_run01, 20/10/2026): all four
        # wheels turn backward for +PWM with ESP32 motor_dir = +1, so -1 here and
        # ESP32 motor_dir = -1 (motor.c). Not yet checked on the HIL bench (wiring
        # ESP32 -> H7): if the closed loop runs away on HIL, flip this sign.
        self.motor_polarity   = np.array([-1.0, -1.0, -1.0, -1.0])

        # ── Motor model ──────────────────────────────────────────────────
        # 'dc'    : command = PWM duty u in [-1, 1] (what H7 sends in the SPI
        #           torque field). Brushed DC motor + gearbox at the wheel shaft:
        #             tau_m = (K/R) * (V * u_eff - K * omega),
        #             u_eff = sign(u) * max(|u| - u0, 0)
        #           friction  b*omega + Tc*sign(omega), static breakaway Ts.
        # 'torque': legacy M6 model, command = torque [N.m], viscous b_w only.
        # Values: spec S01 run01 identification, direction-averaged
        # (05_DATA/results/S01/2026-10-20_run01/identification/plant_params_from_S01.csv,
        # script matlab/identification/s01_derive_plant_params.py). R measured at the
        # driver terminals with a multimeter, about +-15-25 % uncertain; J and b scale with 1/R.
        # RR (index 3) since 03/12: b, Tc, u0, Ts and the knee from the re-measurement after RR
        # lubrication (L188, Liam 03/12; RR lubricated, reported 29/10), [measured: 05_DATA/results/S01/
        # 2026-12-03_run02_RR_sau_boi_tron, fit PLANT_CHIEU/2026-12-03_run02_RR,
        # matlab/identification/s01_refit_rr.py]; K, R, J of RR still S01 run01.
        # RR before: u0 0.05413, Tc 0.02433, b 0.00175, Ts 0.06083, knee 0.21, u_z 0.0170 / 0.1680.
        # J, b, Tc of all four wheels since 03/12 (set A+J, CODE 03/12 after L187): J from the t63 of the
        # steps at levels >= 400 (FL FR RL S01 run01, RR run02), b = (b/J) J, Tc = (Tc/J) J with b/J, Tc/J
        # from the coast runs; Ts = Ts/Tc of the knee fit (2.5; RR 2.75) x Tc [measured: fit
        # 05_DATA/results/PLANT_CHIEU/2026-12-03_run03_C/u0_xint (variant CJ), matlab/identification/
        # s01_fit_dir.py; chosen out of sample, eval_ngoai_mau_out.txt]. K, R, u0, knee, u_z unchanged.
        # Before (A, c918a2c): J 0.00209 0.00236 0.00204 0.00249, b 0.00062 0.00081 0.00074 0.00180,
        # Tc 0.02394 0.02738 0.02347 0.02595, Ts 0.05985 0.06845 0.05868 0.07135.
        # L202 (Liam 06/12 at CODE local_d33cb0e3: "chơi lớn đi, chạy lại toàn bộ để ra một plant mới"): the four
        # wheels use the MEAN of the per-wheel values below (written inside np.mean, FL FR RL RR, each with its
        # own source as before) for the 12 motor arrays motor_K ... motor_brake_c. [calculated: mean of four wheels]
        # Why: the per-wheel set made the plant turn by itself (PWM 500 on all wheels: wz -3.73 deg/s, mostly RR),
        # which the car does not show (03_CODE/docs/2026-12-06_Fable_plant_lech_xe; HIL check
        # 05_DATA/results/CLOSED_LOOP/2026-12-06_thu_plant_4tb).
        self.motor_model  = 'dc'
        self.motor_K      = np.full(4, np.mean([0.30394, 0.32210, 0.30917, 0.28811]))   # [V.s/rad] = [N.m/A]
        self.motor_R      = np.full(4, np.mean([3.31, 3.38, 3.73, 3.95]))               # [ohm]
        self.motor_u0     = np.full(4, np.mean([0.05223, 0.03170, 0.03574, 0.06842]))   # duty offset (brush drop etc.)
        self.motor_Tc     = np.full(4, np.mean([0.02298, 0.02579, 0.02141, 0.02045]))   # Coulomb friction [N.m]
        # Static breakaway torque [N.m] = 2.5 x motor_Tc since 03/12 (low-duty knee below); RR 2.75 x Tc (run02 fit).
        # [measured: S01 run01 steps PWM 50-200, fit 05_DATA/results/PLANT_CHIEU/2026-12-03_run01,
        # matlab/identification/s01_fit_knee.py]; was 0.11878 0.14760 0.10489 0.08129 (u_start rule)
        self.motor_Ts     = np.full(4, np.mean([0.05745, 0.06447, 0.05351, 0.05625]))
        # Low-duty knee and dead zone by direction (Liam 03/12 at THESIS: plant change before the
        # main numbers, part 2). a = |duty|: a >= motor_knee_u -> a - u0 as before (tau, gain
        # unchanged); below, a straight line from (u_z, 0) to (motor_knee_u, motor_knee_u - u0);
        # 0 at or below u_z. u_z by the sign of the duty command before motor_polarity
        # (_pos = PWM > 0 = S01 'pos'). [measured: same fit as motor_Ts]
        self.motor_knee_u = np.full(4, np.mean([0.21, 0.21, 0.21, 0.30]))   # RR 0.30 (run02 fit, grid edge 0.19-0.30)
        self.motor_uz_pos = np.full(4, np.mean([0.1510, 0.1405, 0.1155, 0.0080]))
        self.motor_uz_neg = np.full(4, np.mean([0.1135, 0.1210, 0.1205, 0.1075]))
        self.motor_b      = np.full(4, np.mean([0.0005861, 0.0007324, 0.000644, 0.001416]))   # viscous [N.m.s/rad]
        self.J_wheels     = np.full(4, np.mean([0.002009, 0.002216, 0.001853, 0.001963]))   # wheel+gear+rotor [kg.m^2]
        self.V_batt       = 12.4      # [V] (S01 run01 mean 12.435 V)
        self.motor_enable = 1.0       # 1 = driver enabled; 0 = EN low, motor open (free coast)
        # Static brake (duty 0, EN 1, both half-bridges high; plant_step.brake_torque):
        # tau = -motor_brake_B * omega / (1 + motor_brake_c * |omega|) in place of -K^2/R * omega.
        # [measured: step runs with their 2000 ms brake tail, levels >= 200, both directions, simulated with
        # this plant (J of set A+J); only motor_brake_B, motor_brake_c fitted, all drive-mode values above held
        # fixed; FL FR RL: S01 run01 (V 12.435); RR: S01/2026-12-03_run02_RR_sau_boi_tron (V 12.475, firmware
        # motor_dir -1, L188); 05_DATA/results/PLANT_REFIT/2026-12-03_run02/fit_ham2_rr_run02.csv (Bb, cb),
        # script scripts/fit_ham2.py; brake scenario runs (S02 P1 H1) not in the fit. RR cb at its bound 0.
        # Before (fit on the old J, 2026-12-03_run01): B 0.043527 0.047457 0.038246 0.029456,
        # c 0.031023 0.030161 0.022767 0.011389]
        self.motor_brake_B = np.full(4, np.mean([0.038845, 0.041574, 0.033550, 0.019861]))   # [N.m.s/rad]
        self.motor_brake_c = np.full(4, np.mean([0.024397, 0.023626, 0.019265, 0.000000]))   # [s/rad]
        self.wheels_lifted = False    # True: wheels off the ground, no body coupling (S01 bench)
        self.g         = 9.81     # gravity [m/s²]

        # ── Ground contact (QĐ 25 method A, docs/2026-10-28_Thiet_ke_cach_A_mo_hinh_truot.md) ──
        # 'rigid'   : body follows the wheels (no-slip kinematic constraint), the plant used up to 28/10
        #             (with the rotating-frame term since 28/10, bug HIL-PLANT-ROTFRAME).
        # 'traction': body has its own dynamics (M, Iz); traction torque per wheel
        #             tau_c = C * sat((omega - omega_contact) / omega_s), C = mu_hd * (M g / 4) * r,
        #             omega_contact = row of H_inv times the body velocity.
        # Only for motor_model 'dc' with the wheels on the ground (wheels_lifted is unchanged).
        # 'traction' ignores slip.enabled (the stochastic _apply_slip model is not used with it).
        # Default 'traction' since 28/10 (design note Q3 (a), Liam approved): T-A1..T-A7 passed,
        # 05_DATA/results/SLIP_A/2026-10-28_run03 + rpi5/tests/test_slip_a.py. On the Pi the 1 kHz
        # budget for it is not measured yet (plant_timing.py): run_hil.py --ground rigid falls back.
        self.ground_model = 'traction'
        # Effective wheel-floor mu as the force-gauge test measures it: mu_hd = F_max / (m g),
        # pushing straight or sideways (spec controller-IMU v2.2 §1b.4). Not the material mu:
        # with ideal 45° rollers mu_hd ≈ mu_material / sqrt(2).
        # [measured: mean of 10 runs, floor of the task (indoor tiles), 05_DATA/results/MU_FLOOR/
        # 2026-11-09_run02 (min 0.413, max 0.473); before 09/11: 0.5, assumed]
        self.mu_hd        = np.full(4, 0.436)
        # Creep band of the traction law [rad/s] (C_i / slip_omega_s = creep stiffness): the wheel-to-wheel mismatch
        # (zero mode n = (FL + FR - RL - RR)/4 of the wheel distance) of the real car on the floor.
        # [measured: replay of the logged floor PWM with the floor load below, n per (log, motion class) as XE_THAT
        # b5_che_do_khong.py; fit on 2026-11-20 (C8 run02 + HC), grid + parabola 0.332; n rms fit 13.47 -> 9.86 mm,
        # out of sample (C7_VIDEO 2026-11-16, CAR_FLOOR 2026-11-10) 6.96 -> 6.38 mm; 05_DATA/results/PLANT_TRUOT_CHEO/
        # 2026-12-03_run01/fit_ws.txt (fit_ws.py), thesis repo 647eb5902; Liam 03/12 at CODE (L196): "doi chu, 0,33 da
        # khop voi may log san roi ma"]. Before 03/12: 0.1 [ASSUMPTION — numerical smoothing].
        self.slip_omega_s = 0.33
        # Floor load (rolling resistance of the rollers on the floor), ground_model 'traction' only (wheels_lifted
        # and 'rigid' unchanged): extra Coulomb floor_Tc (also added to the static breakaway Ts) and extra viscous
        # floor_b at the wheel shaft, same for the four wheels (form F2, chosen out of sample over F1 common Coulomb,
        # F3 Coulomb per wheel, F4 Coulomb + viscous per wheel). Before 03/12: none (open loop the plant turned the
        # wheels 1.08-1.59 x the real car on the floor at the same PWM).
        # [measured: replay of the logged PWM of the real car on the floor, open-loop windows of 1 s from the measured
        # state, fit on 2026-11-20 (05_DATA/results/C8/2026-11-20_run02/pi: 17 C8 logs + 5 HC logs), out of sample
        # 2026-11-16 (C7_VIDEO/2026-11-16_buoi_thu) and 2026-11-10 (CAR_FLOOR/2026-11-10_run01): wheel speed rms
        # 1.347 -> 0.870 rad/s; fit 05_DATA/results/PLANT_TRUOT_CHEO/2026-12-03_run01/fit_floor_ws0.1.txt (fit_floor.py);
        # V_batt 12.4 as the plant (battery voltage not logged on the floor: the fit absorbs it)]
        self.floor_Tc     = np.full(4, 0.03310)    # [N.m]
        self.floor_b      = np.full(4, 0.000769)   # [N.m.s/rad]
        # Sub-steps per dt of 'traction' (None = from the stability bound, plant_step.traction_nsub). 7 since 03/12:
        # keeps the accuracy and the Pi time of slip_omega_s 0.1 (whose bound gave 7); with 0.33 the bound gives 2, and
        # 2 sub-steps err up to 0.0028 rad/s in wz (1.6 % of 0.179) and 0.022 rad/s in wheel speed against 50
        # sub-steps (mu 0.436, 4 s open loop), 7 sub-steps 0.00068 (0.4 %) and 0.0056, the level of 0.1 with 7
        # (0.0007, 0.0058). [calculated: CODE check 03/12 (nsub_check.py), via CODE local_a5170e23]. Before: None.
        self.slip_nsub    = 7

        # ── Encoder parameters ───────────────────────────────────────────
        self.enc_ppr          = 1320    # counts/rev, 4x (GB37-520: 11 PPR x 30:1 = 330/ch; x4). Not used by HIL path: H7 ENC_PPR=330 generates pulses
        self.enc_noise_sigma  = 0.02    # Gaussian noise σ on counts
        self.enc_filter_tau   = 0.005   # IIR filter τ [s]

        # ── IMU parameters ───────────────────────────────────────────────
        # Same values as params_mecanum.m: BNO085 measured 11/06/2026 (session log only,
        # raw run pending: tools/imu_capture.py). Not used by the HIL plant: there is no
        # IMU emulation, the ESP32 reads its real BNO085 on the bench.
        self.imu_accel_noise       = 0.01254       # [m/s²]  (was 0.05 before 21/10)
        self.imu_gyro_noise        = 0.00031       # [rad/s] (was 0.002 before 21/10)
        self.imu_rate_hz           = 20            # BNO085 report rate in imu.cpp (50 ms)
        # Delay of the IMU values against the plant state [ms] (gyro and game RV, both): an IMU report carries the
        # body state imu_delay_ms before its time. Used by the HIL plant (hil_node._imu_sample) and fwsim.simulate.
        # [measured: the real car on the floor, gyro (and the yaw rate of the game RV, in phase with it) lags the wheel
        # yaw rate of the encoders 21-31 ms when the body oscillates (HIL plant 2-3 ms); fwsim with the delay against 39
        # floor cells (A-PID G01, G02, A-LADRC G01-G10, B-PID GA2, B-LADRC GA3): G5 rmse 1.88 -> 1.40 deg, yaw
        # oscillation 2-6 Hz rms off by ~17 x -> ~2.5 x, best at 26 ms (PID alone 21, LADRC alone 31); 
        # 05_DATA/results/PLANT_TRE_IMU/2026-12-07_run01 (thesis repo 42d758d31); Liam 07/12 at CODE: sua plant cho HIL
        # truoc, 'duoc, may lam di'. Mechanism not established: drivetrain backlash or sensor delay; a substitute model].
        # Before 07/12: 0 (the plant state of the frame).
        self.imu_delay_ms          = 26
        self.imu_accel_bias_drift  = 0.001
        self.imu_gyro_bias_drift   = 0.0001
        self.imu_filter_tau        = 0.003         # [s]
        self.imu_outlier_accel     = 50.0          # [m/s²]
        self.imu_outlier_gyro      = 20.0          # [rad/s]
        self.imu_adc_bits          = 16
        self.imu_accel_range       = 4 * 9.81      # ±4 g
        self.imu_gyro_range        = 2000 * np.pi / 180   # ±2000 deg/s

        # ── PWM parameters ───────────────────────────────────────────────
        self.pwm_deadband      = 0.02    # fraction of full-scale
        self.pwm_jitter_sigma  = 0.001
        self.pwm_res_bits      = 10

        # ── Sync timing ──────────────────────────────────────────────────
        self.sync_jitter_us   = 5
        self.sync_timeout_us  = 50

        # ── Controller gains (M5.2 optimised) ────────────────────────────
        # Inner PID
        self.pid = dict(Kp=0.04, Ki=0.5, Kd=0.0004)
        # Inner ADRC
        self.adrc = dict(kp=20.0, omega_o=100.0, beta1=200.0, beta2=10000.0,
                         b0=None)          # b0 filled after J_w known
        # Outer position loop
        self.pos_ctrl = dict(
            Kp_pos=6.0, Ki_pos=3.0,
            Kp_theta=8.0, Ki_theta=6.0,
            vx_max=1.5, vy_max=1.5, wz_max=5.0,
        )

        # ── Sub-configs ──────────────────────────────────────────────────
        self.spi         = SpiParams()
        self.slip        = SlipParams()
        self.disturbance = DisturbanceParams()

        # ── Derived matrices (computed once) ─────────────────────────────
        self._compute_kinematics()

    # ─────────────────────────────────────────────────────────────────────

    def _compute_kinematics(self) -> None:
        """
        Compute H_inv, H_fwd, M_eff, M_eff_inv from physical constants.

        Must be called again if r, lx, ly, M, Iz, or J_w is changed.
        Formulation: Taheri 2015 / Muir-Neuman 1987, X-config mecanum.
        """
        r, lx, ly = self.r, self.lx, self.ly
        L = self.lxy_eff   # effective lx + ly of the real car (0.24 geometric, 0.23363 effective)

        # Inverse kinematics: ω = H_inv @ [vx, vy, wz]  — shape (4, 3)
        # Wheel numbering: 1=FL, 2=FR, 3=RL, 4=RR
        self.H_inv = (1.0 / r) * np.array([
            [1.0, -1.0, -L],
            [1.0,  1.0,  L],
            [1.0,  1.0, -L],
            [1.0, -1.0,  L],
        ])

        # Forward kinematics: [vx, vy, wz] = H_fwd @ ω  — shape (3, 4)
        self.H_fwd = np.linalg.pinv(self.H_inv)

        # Effective inertia (Lagrangian, coupled):
        #   M_eff = H_fwd.T @ diag(M, M, Iz) @ H_fwd + J_w * I₄
        # Off-diagonal coupling ≈ 29% of diagonal (body mass via kinematics)
        M_body = np.diag([self.M, self.M, self.Iz])
        J_diag = (np.diag(self.J_wheels) if getattr(self, 'motor_model', 'torque') == 'dc'
                  else self.J_w * np.eye(4))
        if getattr(self, 'wheels_lifted', False):
            self.M_eff = J_diag                      # wheels in the air: no body coupling
        else:
            self.M_eff = self.H_fwd.T @ M_body @ self.H_fwd + J_diag
        self.M_eff_inv = np.linalg.inv(self.M_eff)

        # Ground contact 'traction': rows of H_inv as plain floats (inner loop), and the
        # largest eigenvalue of J^-1 + H_inv diag(M, M, Iz)^-1 H_inv^T [1/(kg m^2)], which
        # sets the fastest slip mode and so the explicit sub-step bound (plant_step.traction_nsub).
        self.H_inv_rows = tuple(tuple(float(v) for v in row) for row in self.H_inv)
        A_slip = (np.linalg.inv(J_diag)
                  + self.H_inv @ np.diag([1.0 / self.M, 1.0 / self.M, 1.0 / self.Iz]) @ self.H_inv.T)
        self.traction_lam_max = float(np.linalg.eigvalsh(A_slip).max())

        # ADRC b0 = 1 / J_eff (effective inertia in forward mode)
        self.adrc['b0'] = 1.0 / (self.M_eff[0, 0])

    def update_physical(self, **kwargs) -> None:
        """
        Update one or more physical parameters and recompute derived matrices.

        Example:
            params.update_physical(M=4.5, b_w=0.003)
        """
        for key, val in kwargs.items():
            if not hasattr(self, key):
                raise AttributeError(f"Unknown parameter: {key}")
            setattr(self, key, val)
        self._compute_kinematics()

    # ── Convenience properties ────────────────────────────────────────────

    @property
    def tau_friction_max(self) -> float:
        """Max static friction torque per wheel [N·m]."""
        return self.slip.mu_static * self.M * self.g / 4.0 * self.r

    @property
    def linear_range_tau(self) -> float:
        """Max torque still in linear (non-saturating) plant regime."""
        return self.omega_max * self.b_w   # ≈ 0.069 N·m  (14% of tau_max)


# ── Module-level singleton ────────────────────────────────────────────────
# Import this in all modules:
#   from params import PARAMS
PARAMS = MecanumParams()
