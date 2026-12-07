function params = params_mecanum()
% PARAMS_MECANUM  All physical and simulation parameters for HIL simulation.
%
% Usage: params = params_mecanum();

    %% --- Simulation ---
    params.dt     = 0.001;    % Timestep (s) — 1 kHz
    params.T_sim  = 10;       % Default simulation duration (s)

    %% --- Mechanical (AGV Mecanum) ---
    params.r      = 0.0485;   % Wheel radius (m) [Liam confirmed 07/11/2026, CODE session]
    params.lx     = 0.12;     % Longitudinal half-distance: center→wheel along body X (m) [Liam confirmed 07/11/2026, CODE session]
    params.ly     = 0.12;     % Lateral half-distance: center→wheel along body Y (m) [Liam confirmed 07/11/2026, CODE session]
    % Effective lx + ly of the yaw kinematics (H_fwd, H_inv below); Iz still from lx, ly; firmware keeps 0.24.
    % [measured: 0.24 x (1 + mean s_enc), 05_DATA/results/XE_THAT/2026-11-21_run01/b2_tong_hop.csv; before 03/12: 0.24]
    % Note: esp32/pose_estimator.m, slip_detector.m read the same H_fwd (MATLAB M6 is reference only).
    params.lxy_eff = 0.23363;
    params.M      = 4.12;    % Total mass (kg) [measured: car with battery 4120 g, Liam 09/11/2026, CODE session]
    params.Iz     = (1/12) * params.M * ((2*params.lx)^2 + (2*params.ly)^2);  % Body yaw inertia (kg·m²) = 0.039552 [calculated: rectangular body; 0.0384 at M = 4]
    params.J_w    = 0.00247;  % Wheel inertia (kg·m²) [from spec]
    params.b_w    = 0.002;    % Wheel viscous friction (N·m·s/rad) [ASSUMPTION — not in spec]
    params.g      = 9.81;     % Gravity (m/s²)

    %% --- Motor / Actuator ---
    params.tau_max   = 0.5;   % Max motor torque (N·m) [ASSUMPTION — not in spec]
    params.omega_max = 34.56; % Max wheel speed (rad/s) [from spec]
    % Motor wiring polarity [FL FR RL RR]: sign of real wheel rotation for a positive
    % command as H7 reads it. S01 run01 (05_DATA/results/S01/2026-10-20_run01): every
    % wheel turns backward for +PWM with firmware motor_dir = +1. [measured]
    params.motor_polarity = [-1; -1; -1; -1];
    % Firmware per-wheel command sign (AGV_FIRMWARE src/motor/motor.c motor_dir),
    % applied in esp32/pwm_output.m. motor_dir .* motor_polarity = +1: wheels turn forward.
    params.motor_dir      = [-1; -1; -1; -1];

    %% --- DC motor model (spec S01 run01, 21/10/2026) ---
    % 'dc'    : plant command = PWM duty u in [-1,1];
    %           tau_m = K/R*(V*u_eff - K*omega), u_eff = sign(u)*max(|u|-u0,0);
    %           friction b*omega + Tc*sign(omega), static breakaway Ts.
    % 'torque': legacy M6 model (command = torque, viscous b_w only).
    % Per-wheel values [FL FR RL RR], direction-averaged, from
    % 05_DATA/results/S01/2026-10-20_run01/identification/plant_params_from_S01.csv
    % (matlab/identification/s01_derive_plant_params.py). R measured with a
    % multimeter at the driver terminals, about +-15-25 % uncertain; J, b scale with 1/R.
    % RR (row 4) since 03/12: b, Tc, u0, Ts, knee from the re-measurement after RR lubrication
    % (L188, Liam 03/12) [measured: 05_DATA/results/S01/2026-12-03_run02_RR_sau_boi_tron, fit
    % PLANT_CHIEU/2026-12-03_run02_RR, matlab/identification/s01_refit_rr.py]; K, R, J still S01 run01.
    % RR before: u0 0.05413, Tc 0.02433, b 0.00175, Ts 0.06083, knee 0.21, u_z 0.0170 / 0.1680.
    % J, b, Tc of all four wheels since 03/12 (set A+J, CODE 03/12 after L187), as rpi5/params.py
    % [measured: PLANT_CHIEU/2026-12-03_run03_C/u0_xint variant CJ, matlab/identification/s01_fit_dir.py].
    % Before: J 0.00209 0.00236 0.00204 0.00249, b 0.00062 0.00081 0.00074 0.00180,
    % Tc 0.02394 0.02738 0.02347 0.02595, Ts 0.05985 0.06845 0.05868 0.07135.
    % L202 (Liam 06/12): the four wheels use the MEAN of the per-wheel values (FL FR RL RR, inside mean(),
    % each with its own source) for the 12 motor arrays, as rpi5/params.py. [calculated: mean of four wheels]
    params.motor_model  = 'dc';
    params.motor.K      = mean([0.30394; 0.32210; 0.30917; 0.28811]) * ones(4, 1);   % [V.s/rad] [measured]
    params.motor.R      = mean([3.31; 3.38; 3.73; 3.95]) * ones(4, 1);               % [ohm] [measured]
    params.motor.u0     = mean([0.05223; 0.03170; 0.03574; 0.06842]) * ones(4, 1);   % duty offset [measured]
    params.motor.Tc     = mean([0.02298; 0.02579; 0.02141; 0.02045]) * ones(4, 1);   % Coulomb [N.m] [measured]
    % Ts = 2.5 x Tc since 03/12, with the low-duty knee below [measured: S01 run01 steps
    % PWM 50-200, fit 05_DATA/results/PLANT_CHIEU/2026-12-03_run01,
    % matlab/identification/s01_fit_knee.py]; was 0.11878 0.14760 0.10489 0.08129 (u_start rule)
    params.motor.Ts     = mean([0.05745; 0.06447; 0.05351; 0.05625]) * ones(4, 1);   % static breakaway [N.m] [measured]
    % Low-duty knee and dead zone by direction (Liam 03/12, plant part 2), as rpi5/params.py:
    % a = |u| >= knee_u: u_eff = a - u0 (unchanged); below, straight line from (u_z, 0) to
    % (knee_u, knee_u - u0); u_z by the sign of the command before motor_polarity
    % (uz_pos = PWM > 0 = S01 'pos'). [measured: same fit as Ts]
    params.motor.knee_u = mean([0.21; 0.21; 0.21; 0.30]) * ones(4, 1);   % RR 0.30 (run02 fit)
    params.motor.uz_pos = mean([0.1510; 0.1405; 0.1155; 0.0080]) * ones(4, 1);
    params.motor.uz_neg = mean([0.1135; 0.1210; 0.1205; 0.1075]) * ones(4, 1);
    params.motor.b     = mean([0.0005861; 0.0007324; 0.000644; 0.001416]) * ones(4, 1);   % viscous [N.m.s/rad] [measured]
    params.J_wheels     = mean([0.002009; 0.002216; 0.001853; 0.001963]) * ones(4, 1);   % [kg.m^2] [measured]
    params.V_batt       = 12.4;    % [V] S01 run01 mean 12.435 V [measured]
    params.motor_enable = 1;       % 1 = driver enabled, 0 = EN low (free coast)
    % Static brake (duty 0, EN 1): tau = -brake_B*omega/(1 + brake_c*|omega|) in place of -K^2/R*omega.
    % [measured: step runs + 2000 ms brake tail on this plant (J of set A+J), drive values held fixed;
    % FL FR RL S01 run01, RR S01 2026-12-03_run02 (L188); 05_DATA/results/PLANT_REFIT/2026-12-03_run02/
    % fit_ham2_rr_run02.csv, scripts/fit_ham2.py. Before (old J): B 0.043527 0.047457 0.038246 0.029456,
    % c 0.031023 0.030161 0.022767 0.011389]
    params.motor.brake_B = mean([0.038845; 0.041574; 0.033550; 0.019861]) * ones(4, 1);   % [N.m.s/rad] [measured]
    params.motor.brake_c = mean([0.024397; 0.023626; 0.019265; 0.000000]) * ones(4, 1);   % [s/rad] [measured]
    params.wheels_lifted = false;  % true = wheels off the ground (S01 bench)
    params.pwm_res   = 1024;  % PWM resolution (10-bit)
    params.deadband  = 0.02;  % PWM deadband fraction [ASSUMPTION]

    %% --- Encoder ---
    params.enc_ppr     = 1320;  % Counts per wheel revolution, 4x decoding [from spec: GB37-520, 11 PPR x 30:1 = 330 pulses/ch/rev; x4 = 1320; matches H7 ENC_PPR=330 and ESP32 PPR=1320] (was 1024 until 2026-10-20)
    params.enc_noise_sigma = 0.02; % Encoder noise std dev (fraction of 1 pulse)
    params.enc_filter_tau  = 0.005; % Encoder reader low-pass filter time constant (s)

    %% --- IMU ---
    % Noise std per IMU sample at imu_rate_hz. [measured] BNO085 on the AGV, standing still,
    % 600 samples / 30 s, TEST_IMU test 6, 11/06/2026 (recorded only in
    % 00_OVERVIEW/Session_Logs/2026-06-11_Session_A_He_thong_hoa_code.md, no raw file yet).
    % To be replaced by the raw IMU noise run (tools/imu_capture.py, 05_DATA/results/IMU_NOISE/).
    % Before 21/10/2026: accel 0.05, gyro 0.005, updated every 1 ms (see use_torque_model.m).
    params.imu_accel_noise  = 0.01254; % Accelerometer noise std dev (m/s²) [measured, accel_z]
    params.imu_gyro_noise   = 0.00031; % Gyroscope noise std dev (rad/s) [measured]
    params.imu_rate_hz      = 20;      % Output rate (Hz): imu.cpp enables reports at 50 ms; held between samples [from firmware]
    params.imu_accel_bias0  = 0.01;    % Initial accel bias (m/s²)
    params.imu_gyro_bias0   = 0.001;   % Initial gyro bias (rad/s)
    params.imu_bias_drift   = 1e-5;    % Bias random walk coefficient
    params.imu_filter_tau   = 0.003;   % IMU reader low-pass filter time constant (s)
    params.imu_outlier_accel = 50;     % Outlier rejection threshold for accel (m/s²)
    params.imu_outlier_gyro  = 20;     % Outlier rejection threshold for gyro (rad/s)

    %% --- PID Controller ---
    % Tuned via systematic sweep (tune_gains.m)
    % Inner BW ≈ 11 rad/s (1.7 Hz), settling ~0.36s
    % At startup error 20 rad/s: τ_cmd = 0.8 N·m → brief saturation, OK with anti-windup
    params.pid.Kp = 0.04;
    params.pid.Ki = 0.5;
    params.pid.Kd = 0.0004;

    %% --- ADRC Controller ---
    % Tuned via systematic sweep + noise diagnosis
    % Controller BW ω_c = kp = 20 rad/s (3.2 Hz)
    % ESO BW ω_o = 100 rad/s (reduced from 200: ω_o=200 amplifies encoder noise
    %   on low-speed trajectories with only +0.1mm impact on circle)
    % ESO/controller ratio = 5× (balanced observation vs noise rejection)
    params.adrc.b0        = 1 / params.J_w;   % Control gain estimate (~405)
    params.adrc.eso_beta1 = 200;               % ESO gain 1 = 2*w_o
    params.adrc.eso_beta2 = 10000;             % ESO gain 2 = w_o^2
    params.adrc.kp        = 20;                % State feedback gain = w_c

    %% --- SPI Interface ---
    params.spi.float_bits = 16;   % Simulated quantization bits for fixed-point
    params.spi.tau_range   = 1.0;  % Full-scale range for torque channel (N·m)
    params.spi.state_ranges = [5; 5; pi; 3; 3; 10; ...
                               40; 40; 40; 40];  % Full-scale range per state

    %% --- IMU ADC (on H7, encoding for UART) ---
    params.imu_adc_bits   = 16;              % ADC resolution
    params.imu_accel_range = 4 * 9.81;       % ±4g full-scale (m/s²)
    params.imu_gyro_range  = 2000 * pi/180;  % ±2000 deg/s full-scale (rad/s)

    %% --- PWM Capture ---
    params.pwm_jitter_sigma = 0.001;  % PWM capture timing jitter (fraction of duty cycle)

    %% --- GPIO Sync ---
    params.sync_jitter_us   = 5;      % Timing jitter std dev (microseconds)
    params.sync_timeout_us  = 50;     % Sync timeout threshold (microseconds)

    %% --- Kinematics matrices ---
    % Forward kinematics: v_body = H_fwd * omega_wheel
    r_ = params.r; L_ = params.lxy_eff;   % effective lx + ly (was params.lx + params.ly = 0.24 before 03/12)
    params.H_fwd = (r_/4) * [1  1  1  1;
                              -1  1  1 -1;
                              -1/L_  1/L_  -1/L_  1/L_];  % 3×4

    % Inverse kinematics: omega_wheel = H_inv * v_body
    params.H_inv = (1/r_) * [1 -1 -L_;
                              1  1  L_;
                              1  1 -L_;
                              1 -1  L_];  % 4×3

    %% --- Effective inertia (Lagrangian, no-slip) ---
    % M_eff = (r/4)^2 * K^T * diag(M,M,Iz) * K + J_w * I_4
    % K = H_fwd / (r/4) = [1 1 1 1; -1 1 1 -1; -1/L 1/L -1/L 1/L]
    K_ = [1  1  1  1;
         -1  1  1 -1;
         -1/L_  1/L_  -1/L_  1/L_];
    M_body = diag([params.M, params.M, params.Iz]);
    M_body_wheel = (r_/4)^2 * (K_' * M_body * K_);
    params.M_eff_torque = M_body_wheel + params.J_w * eye(4);          % legacy model
    params.M_eff_dc     = M_body_wheel + diag(params.J_wheels);       % DC model, on ground
    params.M_eff_lifted = diag(params.J_wheels);                      % DC model, wheels lifted
    params.M_eff_torque_inv = inv(params.M_eff_torque);
    params.M_eff_dc_inv     = inv(params.M_eff_dc);
    params.M_eff_lifted_inv = inv(params.M_eff_lifted);
    params.M_eff     = params.M_eff_torque;       % kept for code that reads M_eff (ADRC b0, scripts)
    params.M_eff_inv = params.M_eff_torque_inv;

    %% --- Position Controller (outer loop) ---
    % Tuned via systematic sweep (tune_gains.m)
    % Outer BW ~1.0 Hz (Kp_pos=6.0), Ti_pos = 2.0s, Ti_theta = 1.3s
    % BW ratios: ADRC_inner/outer = 3.3×, PID_inner/outer = 1.8×
    params.pos_ctrl.Kp_pos   = 6.0;    % Position proportional gain (1/s)
    params.pos_ctrl.Ki_pos   = 3.0;    % Position integral gain (1/s²)
    params.pos_ctrl.Kp_theta = 8.0;    % Heading proportional gain (1/s)
    params.pos_ctrl.Ki_theta = 6.0;    % Heading integral gain (1/s²)
    params.pos_ctrl.vx_max   = 1.5;    % Max forward velocity command (m/s)
    params.pos_ctrl.vy_max   = 1.5;    % Max lateral velocity command (m/s)
    params.pos_ctrl.wz_max   = 5.0;    % Max yaw rate command (rad/s)

    %% --- Wheel Slip Model (M6) ---
    % Physics: F_N = M*g/4 per wheel, tau_max_friction = mu * F_N * r
    % At nominal: tau_max_friction = 0.8 * (4*9.81/4) * 0.0485 = 0.381 N·m
    % Since tau_max = 0.5 N·m > 0.381 → slip CAN occur at high torque
    params.slip.enabled          = false;  % default OFF, M6 scripts enable explicitly
    params.slip.mu_static        = 0.8;    % static friction coefficient (dry concrete)
    params.slip.mu_kinetic       = 0.5;    % kinetic friction during slip (~63% of static)
    params.slip.prob_spontaneous = 0.002;  % probability of random slip per wheel per step
    params.slip.noise_sigma      = 0.15;   % stochastic variation of kinetic friction (σ)
    params.slip.detect_threshold = 0.15;   % slip ratio threshold for detection (15%)
    params.slip.imu_wz_threshold = 0.5;    % IMU yaw rate mismatch threshold (rad/s)

    %% --- Ground contact, QD 25 method A (28/10/2026) ---
    % PYTHON ONLY: rpi5/params.py + rpi5/plant_step.py (ground_model 'traction'); M6 MATLAB is
    % reference only since 21/10, method A is not ported (Liam 28/10, design note Q5).
    % Lines kept here so the two parameter files stay in step.
    params.ground_model = 'rigid';         % MATLAB has 'rigid' only; Python default is 'traction' since 28/10
    params.mu_hd        = 0.436 * ones(1,4); % effective mu = F_max/(m g) of the force-gauge test [measured: mean of 10 runs, 05_DATA/results/MU_FLOOR/2026-11-09_run02; 0.5 assumed before 09/11]
    params.slip_omega_s = 0.33;            % creep band of the traction law (rad/s) [measured: zero mode n of the floor logs with the floor load, fit 2026-11-20 C8 run02 + HC, out of sample C7_VIDEO 2026-11-16 + CAR_FLOOR 2026-11-10, 05_DATA/results/PLANT_TRUOT_CHEO/2026-12-03_run01/fit_ws.txt, thesis repo 647eb5902; Liam 03/12 L196]; before 03/12: 0.1 [ASSUMPTION — numerical smoothing]
    params.slip_nsub    = 7;               % sub-steps per 1 ms of 'traction' (Python only) [calculated: keeps the accuracy and Pi time of omega_s 0.1 (bound gave 7); CODE check 03/12]; before 03/12: none (from the stability bound)
    params.imu_delay_ms = 26;              % delay of the IMU values against the plant state, ms (Python HIL plant and fwsim only) [measured: floor gyro vs encoder yaw rate 21-31 ms, fit over 39 floor cells best at 26 ms, 05_DATA/results/PLANT_TRE_IMU/2026-12-07_run01, thesis repo 42d758d31; Liam 07/12]; before 07/12: 0
    % Floor load (rolling resistance on the floor), Python 'traction' only (03/12/2026, see params.py): extra
    % Coulomb (also added to Ts) and viscous friction at the wheel shaft, same for the four wheels (form F2).
    % [measured: replay of the logged floor PWM, fit 2026-11-20 C8 run02 + HC, out of sample C7_VIDEO 2026-11-16 and
    % CAR_FLOOR 2026-11-10, wheel speed rms 1.347 -> 0.870 rad/s; 05_DATA/results/PLANT_TRUOT_CHEO/2026-12-03_run01/fit_floor_ws0.1.txt]
    params.floor_Tc     = 0.03310 * ones(1,4);   % N.m
    params.floor_b      = 0.000769 * ones(1,4);  % N.m.s/rad

    %% --- Load Disturbance (M6) ---
    % External torque disturbance applied to wheels (step/ramp/random)
    % Applied in simulation loop, not inside plant_step
    params.disturbance.enabled = false;  % default OFF
    params.disturbance.type    = 'none'; % 'step' | 'ramp' | 'random' | 'combined'
    params.disturbance.magnitude = 0.05; % N·m (10% of tau_max)
    params.disturbance.start_time = 3.0; % when disturbance begins (s)
    params.disturbance.ramp_rate  = 0.02; % N·m/s for ramp disturbance
    params.disturbance.random_sigma = 0.03; % σ for random disturbance (N·m)

    %% --- State vector info ---
    params.n_states = 10;
    params.n_wheels = 4;
    params.state_names = {'x','y','theta','vx','vy','wz','w1','w2','w3','w4'};

end
