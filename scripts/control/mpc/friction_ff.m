function u_ff = friction_ff(t, REF_qd, ff, sgn, Ts)
%#codegen
% Friction compensator, same law as the other controllers (parameters.m, section 7):
%   u_ff_i = fc_on * ( Vc_ff_i*tanh(w/w_eps) - bv_i*w ),   w = reference MOTOR speed
% Coulomb friction minus the viscous part already in the k_load design model
% (bv = 1/k_load - 1/k_fric). Read T_ff ahead (ff.lead = round(T_ff/Ts)).
% Same code as the "Friction FF" block of Model_MPC.slx and CNC_MPC.slx.
% t: time [s];  REF_qd [2 x n] reference joint speed [rad/s] (prepare_mpc)
% ff: struct with fields on, Vc[1x2], bv[1x2], eps, lead (samples), set in prepare_mpc
k   = round(t/Ts);
i   = min(k + 1 + ff.lead, size(REF_qd, 2));   % reference speed T_ff ahead (loop delay)
u_ff = zeros(2, 1);
for m = 1:2
    w = sgn(m)*REF_qd(m, i);                  % motor speed (V > 0 -> w > 0)
    u_ff(m) = ff.on * (ff.Vc(m)*tanh(w/ff.eps) - ff.bv(m)*w);
end
end
