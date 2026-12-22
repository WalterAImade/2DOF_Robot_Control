function u_ff = friction_ff(t, REF_qd, ff, sgn, Ts)
%#codegen
% Friction compensator from the REFERENCE joint speed, same law as the other controllers:
%   u_ff = on * ( Vc*tanh(w/eps) - bv*w ),  w = reference motor speed
% t: time [s];  REF_qd [2 x n] reference joint speed [rad/s] (prepare_mpc)
% ff: struct with fields on, Vc[1x2], bv[1x2], eps, lead (samples)
k   = round(t/Ts);
i   = min(k + 1 + ff.lead, size(REF_qd, 2));   % reference speed slightly ahead (actuator delay)
u_ff = zeros(2, 1);
for m = 1:2
    w = sgn(m)*REF_qd(m, i);                  % motor speed (V > 0 -> w > 0)
    F = ff.Vc(m)*tanh(w/ff.eps) - ff.bv(m)*w;
    u_ff(m) = ff.on * F;                      % voltage with the sign of the motor speed
end
end
