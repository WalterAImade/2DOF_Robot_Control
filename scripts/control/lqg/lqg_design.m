function lqg_design(file)
%LQG_DESIGN  Kalman filter + LQR of both motors, saved in "file" (data/lqg/kf_lab.mat).
% Q_omega and Q_d were estimated on the bench data with kalman/datiKFProcessing.m; here only
% the final gains are computed from them, so no experimental data is needed. Called by setup.m.
parameters;                                    % k_*_load, tau_*_load

mot        = {'3165', '3166'};
k          = [k_3165_load,   k_3166_load];
tau        = [tau_3165_load, tau_3166_load];
Q_omega    = [0.20289766899560593, 0.04455575829482027];
Q_d        = [0.016015391878898746, 0.07645790682387069];
fattore_Rn = [20, 10];                         % slower observer, less encoder noise on u
R_enc      = (2*pi/4096)^2/12 * 0.002;         % encoder quantization, spectral density [rad^2 s]

% LQR, Bryson weights: accepted errors on angle, speed and voltage
theta_max = 10*pi/180;  omega_max = 5;  u_max = 6;
Qx = diag([1/theta_max^2, 1/omega_max^2]);  Ru = 1/u_max^2;

S = struct();
for i = 1:2
    % state [theta; omega; d], d = input disturbance [V]
    Aa = [0 1 0; 0 -1/tau(i) k(i)/tau(i); 0 0 0];
    Ba = [0; k(i)/tau(i); 0];
    Ca = [1 0 0];
    Qn = diag([0, Q_omega(i), Q_d(i)]);
    Rn = R_enc*fattore_Rn(i);
    L  = lqe(Aa, eye(3), Ca, Qn, Rn);

    kf = struct('Aa', Aa, 'Ba', Ba, 'Ca', Ca, 'L', L, 'Qn', Qn, 'Rn', Rn, ...
                'Rn_fisica', R_enc, 'fattore_Rn', fattore_Rn(i), 'K', k(i), 'tau', tau(i), ...
                'Qw_opt', Q_omega(i), 'Qd_opt', Q_d(i));
    kf.obs = ss(Aa - L*Ca, [Ba, L], eye(3), 0);          % observer, inputs [u; theta]
    kf.lqr = struct('theta_max', theta_max, 'omega_max', omega_max, 'u_max', u_max);
    S.(['kf' mot{i}])   = kf;
    S.(['klqg' mot{i}]) = lqr(Aa(1:2,1:2), Ba(1:2), Qx, Ru);
end
save(file, '-struct', 'S');
end
