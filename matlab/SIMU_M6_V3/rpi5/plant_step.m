function x_new = plant_step(x, tau, params, dt, tau_ext)
% PLANT_STEP  Mecanum AGV dynamics — kinematics + dynamics + optional wheel slip.
%
% NOTE 28/10/2026 (bug HIL-PLANT-ROTFRAME, not fixed here: M6 MATLAB is reference
% only since 21/10): this model leaves out the body's rotating-frame term
% M * wz x v_body (centripetal / Coriolis), so turning while moving needs no lateral
% force. Fixed in the Python plant (rpi5/plant_step.py rotating_frame_torque).
%
% Model (Lagrangian, no-slip baseline):
%   M_eff * d(omega)/dt = tau_eff - b_w * omega
%   v_body = H_fwd * omega   (forward kinematics)
%   d(pose)/dt = rotation(theta) * v_body
%
% Wheel slip model (M6, when params.slip.enabled = true):
%   For each wheel:
%     F_N = M*g/4 (normal force, equal weight distribution)
%     tau_friction_max = mu_static * F_N * r (max torque before slip)
%     If |tau_i| > tau_friction_max  OR  spontaneous event:
%       tau_eff_i = sign(tau_i) * mu_kinetic/mu_static * tau_friction_max
%                   + stochastic noise
%       → wheel spins faster (less ground resistance)
%       → body receives less force (reduced traction)
%     Else:
%       tau_eff_i = tau_i (full traction, no slip)
%
% This models the key physical effect: during slip, the wheel-ground
% friction drops from static to kinetic, reducing force transmission.
% ADRC ESO should estimate this force loss as part of z2 (disturbance).
%
% Integration: semi-implicit Euler with midpoint rotation for pose.
%
% Input:
%   x      [10x1] state: [x,y,theta, vx,vy,wz, w1,w2,w3,w4]
%   tau    [4x1]  'torque' model: applied torques (N.m); 'dc' model (default since
%                 21/10/2026): PWM duty in [-1,1] as H7 delivers it
%   tau_ext [4x1] optional external wheel torques (load, faults) [N.m]
%   params [struct] from params_mecanum (with optional .slip struct)
%   dt     [scalar] timestep (s)
% Output:
%   x_new  [10x1] next state

    % Extract current state
    theta = x(3);
    omega = x(7:10);  % wheel speeds [4x1]

    if nargin < 5 || isempty(tau_ext)
        tau_ext = zeros(4, 1);       % external torques at the wheels (load, faults) [N.m]
    end
    is_dc = isfield(params, 'motor_model') && strcmp(params.motor_model, 'dc');
    lifted = is_dc && isfield(params, 'wheels_lifted') && params.wheels_lifted;

    if is_dc
        % --- DC motor model (spec S01): tau is the PWM duty u in [-1,1] ---
        u = max(-1, min(1, tau(:))) .* params.motor_polarity(:);
        m = params.motor;
        a = abs(u);                                  % low-duty knee, as rpi5/plant_step.effective_duty
        uz = m.uz_neg;
        pos = u .* params.motor_polarity(:) > 0;
        uz(pos) = m.uz_pos(pos);
        knee = max((m.knee_u - m.u0) .* (a - uz) ./ (m.knee_u - uz), 0);
        lin = max(a - m.u0, 0);
        u_eff = sign(u) .* knee;
        u_eff(a >= m.knee_u) = sign(u(a >= m.knee_u)) .* lin(a >= m.knee_u);
        tau_m = m.K ./ m.R .* (params.V_batt * u_eff - m.K .* omega) * params.motor_enable;
        if isfield(m, 'brake_B')     % duty 0, EN 1: static brake (rpi5/plant_step.py brake_torque)
            brk = (u == 0);
            tau_b = -m.brake_B .* omega ./ (1 + m.brake_c .* abs(omega)) * params.motor_enable;
            tau_m(brk) = tau_b(brk);
        end
        tau_m = tau_m + tau_ext(:);
        if ~lifted
            tau_m = apply_slip(tau_m, params);
        end
        moving = abs(omega) > 1e-3;
        stuck  = ~moving & (abs(tau_m) <= m.Ts);                   % static friction holds
        tau_f  = m.b .* omega + m.Tc .* sign(omega);
        tau_f(~moving & ~stuck) = m.Tc(~moving & ~stuck) .* sign(tau_m(~moving & ~stuck));
        tau_net = tau_m - tau_f;
        tau_net(stuck) = 0;
        if lifted
            Minv = params.M_eff_lifted_inv;
        else
            Minv = params.M_eff_dc_inv;
        end
        omega_new = omega + dt * (Minv * tau_net);
        omega_new(stuck) = 0;
        % friction alone must not reverse a wheel within one step: stop it
        crossed = moving & (sign(omega_new) ~= sign(omega)) & (abs(tau_m) <= m.Ts);
        omega_new(crossed) = 0;
    else
        % --- Legacy M6 torque model ---
        if isfield(params, 'motor_polarity')
            tau = tau .* params.motor_polarity(:);   % motor wiring polarity
        end
        tau = tau + tau_ext(:);
        tau_eff = apply_slip(tau, params);
        % M_eff * d(omega)/dt = tau_eff - b_w * omega
        Minv = params.M_eff_inv;
        if isfield(params, 'M_eff_torque_inv'), Minv = params.M_eff_torque_inv; end
        domega = Minv * (tau_eff - params.b_w * omega);
        omega_new = omega + dt * domega;
        % Clamp to max wheel speed
        omega_new = max(-params.omega_max, min(params.omega_max, omega_new));
    end

    if lifted
        % Wheels in the air: body does not move
        x_new = [x(1:3); 0; 0; 0; omega_new];
        return;
    end

    % --- Step 2: Forward kinematics ---
    % Body velocities from wheel speeds (kinematic constraint)
    v_body = params.H_fwd * omega_new;  % [vx; vy; wz] in body frame
    vx_new = v_body(1);
    vy_new = v_body(2);
    wz_new = v_body(3);

    % --- Step 3: Pose integration (midpoint rotation) ---
    theta_mid = theta + wz_new * dt / 2;
    cos_t = cos(theta_mid);
    sin_t = sin(theta_mid);

    x_pos_new = x(1) + (vx_new * cos_t - vy_new * sin_t) * dt;
    y_pos_new = x(2) + (vx_new * sin_t + vy_new * cos_t) * dt;
    theta_new = theta + wz_new * dt;

    % Normalize theta to [-pi, pi]
    theta_new = mod(theta_new + pi, 2*pi) - pi;

    % --- Assemble new state ---
    x_new = [x_pos_new;
             y_pos_new;
             theta_new;
             vx_new;
             vy_new;
             wz_new;
             omega_new];

end

function tau_eff = apply_slip(tau, params)
% Wheel slip model (M6), unchanged; returns tau when slip is disabled.
    tau_eff = tau;  % default: full traction
    if isfield(params, 'slip') && params.slip.enabled
        F_N = params.M * params.g / 4;  % normal force per wheel (equal distribution)
        tau_static_max = params.slip.mu_static * F_N * params.r;  % max static friction torque
        mu_ratio = params.slip.mu_kinetic / params.slip.mu_static;  % kinetic/static ratio

        for i = 1:4
            is_slipping = false;

            % Condition 1: torque exceeds static friction limit
            if abs(tau(i)) > tau_static_max
                is_slipping = true;
            end

            % Condition 2: spontaneous slip (surface imperfections, random)
            if rand < params.slip.prob_spontaneous
                is_slipping = true;
            end

            if is_slipping
                % During slip: effective torque drops to kinetic friction level
                % with stochastic variation
                noise = 1 + params.slip.noise_sigma * randn;
                noise = max(0.5, min(1.5, noise));  % bound noise factor

                tau_kinetic = tau_static_max * mu_ratio * noise;
                tau_eff(i) = sign(tau(i)) * min(abs(tau(i)), tau_kinetic);

                % If tau was below kinetic level (spontaneous slip only),
                % reduce by a random fraction
                if abs(tau(i)) <= tau_kinetic
                    slip_severity = 0.3 + 0.4 * rand;  % lose 30-70% of torque
                    tau_eff(i) = tau(i) * (1 - slip_severity);
                end
            end
        end
    end
end
