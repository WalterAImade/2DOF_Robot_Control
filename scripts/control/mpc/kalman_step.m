function [xhat, dhat] = kalman_step(y, u_prev, Aa, Ba, Ca, x0, L)
%#codegen
% MATLAB Function block: steady-state Kalman filter with input-disturbance states.
%   y      [2x1] measured joint angles [rad]  (encoder deg * pi/180)
%   u_prev [2x1] input APPLIED at the previous sample [V] (after the saturation, Unit Delay)
%   Aa, Ba, Ca, L, x0 : PARAMETERS  (est.Aa, est.Ba, est.Ca, est.L, initial state)
% Outputs (estimate at time k, after using y_k):
%   xhat [(4+2Nd)x1] = [phi; dphi; theta; dtheta; delayed inputs]   dhat [2x1] input disturbance [V]
% Model: xa = [x; d], x_{k+1} = A x + B (u + d), d_{k+1} = d, y = [phi; theta]
 
persistent xa
if isempty(xa)
    xa = x0;                       % start: robot at home, at rest, no disturbance
else
    xa = Aa*xa + Ba*u_prev;        % time update with the input actually applied at k-1
end
xa = xa + L*(y - Ca*xa);           % measurement update with y_k
 
nxa  = numel(xa);                  % [x_motor (4); delayed inputs (2*Nd); d (2)]
xhat = xa(1:nxa-2);                % model state, size set by prepare_mpc (4 + 2*Nd)
dhat = xa(nxa-1:nxa);              % input disturbance [V]
end
 
