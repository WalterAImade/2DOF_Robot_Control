%% CHECK_TRAJECTORY - workspace and voltage check of a path, before running it
%   1. path of genera_traiettoria.m
%   2. joint angles (inverse kinematics), working region: S1, S2, P (singularities_check.m)
%      keep the sign they have at home, margin from the nearest singular curve >= 4 deg
%   3. feedforward voltage, u_ff(s) = |s*q' + s^2*tau*q''|/K + Vc for a lap s times faster
%   4. lap time that gives each target voltage
clear; clc; close all
here = fileparts(mfilename('fullpath'));
addpath(here);
run(fullfile(here, '..', 'parameters.m'));

%% 1. Settings
path_name     = 'prova_finale';      % path of genera_traiettoria.m
q_margin_warn = 4;                   % [deg] warning when closer than this to a singularity
sing_step     = 0.25;                % [deg] grid of the singular curves
u_targets     = [3 6];               % [V] peak feedforward voltages wanted

k   = [k_3165_load,   k_3166_load];  % [rad/(V s)] [phi, theta]
tau = [tau_3165_load, tau_3166_load];% [s]
Vc  = [Vc_3165_ff,    Vc_3166_ff];   % [V]

%% 2. Path
traj = genera_traiettoria(path_name, 'verifica', false);
t = traj.t;  Ts = traj.Ts;  N = traj.N;
P = [traj.x, traj.y];  V = [traj.vx, traj.vy];

%% 3. Inverse kinematics (Newton, starting from home q = [0 0] and then from the last q)
q  = zeros(N, 2);   % [rad] [phi, theta]
dq = zeros(N, 2);   % [rad/s]
ik_ok = true(N, 1);   % false = no joint angles reach the point (outside the workspace)
qn = [0; 0];
for n = 1:N
    for it = 1:30
        r = fk(qn, l) - P(n, :)';
        if norm(r) < 1e-12, break, end
        qn = qn - jac(qn, l)\r;
    end
    ik_ok(n) = isreal(qn) && all(isfinite(qn)) && norm(fk(qn, l) - P(n, :)') < 1e-9;
    qn = real(qn);
    q(n, :)  = qn';
    dq(n, :) = (jac(qn, l)\V(n, :)')';     % joint speed from the tip speed
end
ddq = [zeros(1, 2); diff(dq)/Ts];           % joint acceleration (numerical)

%% 3b. Working region (singularities as in model_id/singularities_check.m)
% Valid sample: the inverse kinematics converges and the factors S1 (serial left),
% S2 (serial right), P (parallel, B C D aligned) have the same sign as at home.
% Margin: distance in joint space [deg] from the nearest singular configuration.
Q_sing  = sing_curves(l, sing_step);               % [rad] points of the singular curves
F_home  = sing_factors([0 0], l);
crossed = ~ik_ok | any(sign(sing_factors(q, l)) ~= F_home, 2);
marg    = sing_margin(q, Q_sing);                  % [deg]

%% 4. Feedforward voltage of each joint
u_ff = abs(dq + tau.*ddq)./k + Vc.*(abs(dq) > 1e-3);

%% 5. Summary
qd = rad2deg(q);
names = {'phi  (left motor) ', 'theta (right motor)'};
fprintf('\n========== TRAJECTORY CHECK ==========\n');
fprintf('%-20s %9s %9s %10s %12s %9s\n', 'joint', 'min [deg]', 'max [deg]', 'max speed', 'max accel', 'max u_ff');
fprintf('%-20s %9s %9s %10s %12s %9s\n', '', '', '', '[rad/s]', '[rad/s^2]', '[V]');
for i = 1:2
    fprintf('%-20s %9.1f %9.1f %10.2f %12.1f %9.2f\n', names{i}, min(qd(:, i)), max(qd(:, i)), ...
            max(abs(dq(:, i))), max(abs(ddq(:, i))), max(u_ff(:, i)));
end
[m_min, n_min] = min(marg);
fprintf('Working region: min distance from a singularity %.1f deg at t = %.2f s, [phi, theta] = [%.1f, %.1f] deg\n', ...
        m_min, t(n_min), qd(n_min, 1), qd(n_min, 2));
if any(crossed)
    n_x = find(crossed, 1);
    fprintf('NOT OK: the path leaves the working region at t = %.2f s, [phi, theta] = [%.1f, %.1f] deg: make the path smaller or move it.\n', ...
            t(n_x), qd(n_x, 1), qd(n_x, 2));
elseif m_min < q_margin_warn
    fprintf('WARNING: the path gets within %.1f deg of a singularity (warning below %g deg).\n', m_min, q_margin_warn);
else
    fprintf('OK: path inside the working region, margin %.1f deg. The speed does not change the angles.\n', m_min);
end

%% 6. Voltage of every lap and lap time for the target voltages
laps  = traj.fasi([traj.fasi.giro] > 0);
fprintf('\n%-12s %4s %8s %9s', 'shape', 'lap', 'T [s]', 'u_ff [V]');
fprintf('   T @ %g V', u_targets);  fprintf('\n');
for i = 1:numel(laps)
    in   = t >= laps(i).t_ini & t < laps(i).t_fin;
    peak = @(s) max(max(abs(s*dq(in, :) + s^2*tau.*ddq(in, :))./k + Vc));
    fprintf('%-12s %4d %8.2f %9.2f', laps(i).gruppo, laps(i).giro, laps(i).periodo, peak(1));
    for u = u_targets                          % bisection on s, u_ff grows with s
        lo = 0.01;  hi = 50;
        for it = 1:60
            mid = (lo + hi)/2;
            if peak(mid) < u, lo = mid; else, hi = mid; end
        end
        fprintf(' %9.2f', laps(i).periodo/lo);
    end
    fprintf('\n');
end

%% 7. Plots
figure('Name', 'Trajectory check', 'Color', 'w');
tiledlayout(1, 3, 'TileSpacing', 'compact');
nexttile; hold on; grid on; box on; axis equal
Qs = rad2deg(Q_sing);
plot(Qs(:, 1), Qs(:, 2), 'r.', 'MarkerSize', 3);
plot(qd(:, 1), qd(:, 2), 'k-', 'LineWidth', 1.2);
plot(qd(n_min, 1), qd(n_min, 2), 'mo', 'MarkerSize', 8, 'LineWidth', 1.5);
span = max(abs(qd(:))) + 15;  xlim([-span span]);  ylim([-span span]);
xlabel('\phi (3165) [deg]');  ylabel('\theta (3166) [deg]');
legend('singularities', 'path', 'closest point', 'Location', 'best');
nexttile; hold on; grid on; box on
plot(t, marg, 'k-');  yline(q_margin_warn, 'r--', 'warning');
xlabel('t [s]');  ylabel('distance from a singularity [deg]');
nexttile; hold on; grid on; box on
plot(t, u_ff);  yline(Vmax, 'r--');
xlabel('t [s]');  ylabel('u_{ff} [V]');  legend('3165', '3166', 'Location', 'best');

%% ---------------- local functions ----------------
function p = fk(q, l)
% Tip C of the four-bar linkage (kinematics.m): B = l[cos phi; sin phi],
% D = [2l - l sin theta; l cos theta], C on the perpendicular of BD.
phi = q(1);  th = q(2);
a = 2 - sin(th) - cos(phi);            % (Dx - Bx)/l
b = cos(th) - sin(phi);                % (Dy - By)/l
s = sqrt(a^2 + b^2);                   % |BD|/l
h = l*sqrt(1 - s^2/4);                 % distance of C from the midpoint of BD
p = [l/2*(2 - sin(th) + cos(phi)) - h*b/s;
     l/2*(cos(th) + sin(phi))     + h*a/s];
end

function J = jac(q, l)
% Jacobian dp/dq by central differences (accurate enough for the check).
e = 1e-7;
J = [fk(q + [e; 0], l) - fk(q - [e; 0], l), fk(q + [0; e], l) - fk(q - [0; e], l)]/(2*e);
end

function [F, s2] = sing_factors(q, l)
% Singularity factors of model_id/singularities_check.m for the rows q = [phi theta] [rad]:
% F = [S1 S2 P] (serial left, serial right, parallel = det(Jx)/l^2), all +1 at home.
% s2 = |BD|^2/l^2 (the linkage closes for 0 < s2 <= 4).
phi = q(:, 1);  th = q(:, 2);
Bx = l*cos(phi);           By = l*sin(phi);
Dx = 2*l - l*sin(th);      Dy = l*cos(th);
dx = Dx - Bx;  dy = Dy - By;
s2 = (dx.^2 + dy.^2)/l^2;
s  = l*sqrt(s2);
h  = l*sqrt(max(1 - s2/4, 0));
Cx = (Bx + Dx)/2 - h.*dy./s;
Cy = (By + Dy)/2 + h.*dx./s;
S1 = ((Cx - Bx).*(-l*sin(phi)) + (Cy - By).*( l*cos(phi)))/l^2;
S2 = ((Cx - Dx).*(-l*cos(th))  + (Cy - Dy).*(-l*sin(th)))/l^2;
P  = ((Cx - Bx).*(Cy - Dy) - (Cy - By).*(Cx - Dx))/l^2;
F  = sign([S1 S2 P]);
F(s2 > 4 + 1e-9 | s2 < 1e-10, :) = NaN;   % linkage open or B = D: never "same sign"
end

function Q = sing_curves(l, step_deg)
% Points [phi theta] [rad] of every singular curve on a joint grid of -180..180 deg
% (zero contours of S1, S2, s2 = 4, plus the degenerate point B = D).
g = deg2rad(-180:step_deg:180);
[PH, TH] = meshgrid(g, g);
q = [PH(:), TH(:)];
phi = q(:, 1);  th = q(:, 2);
Bx = l*cos(phi);  By = l*sin(phi);  Dx = 2*l - l*sin(th);  Dy = l*cos(th);
dx = Dx - Bx;  dy = Dy - By;
s2 = (dx.^2 + dy.^2)/l^2;
s  = l*sqrt(s2);  h = l*sqrt(max(1 - s2/4, 0));
Cx = (Bx + Dx)/2 - h.*dy./s;   Cy = (By + Dy)/2 + h.*dx./s;
S1 = ((Cx - Bx).*(-l*sin(phi)) + (Cy - By).*( l*cos(phi)))/l^2;
S2 = ((Cx - Dx).*(-l*cos(th))  + (Cy - Dy).*(-l*sin(th)))/l^2;
bad = s2 > 4 + 1e-9 | s2 < 1e-10;
S1(bad) = NaN;  S2(bad) = NaN;
sz = size(PH);
Q = [contour_points(g, reshape(S1, sz), 0);
     contour_points(g, reshape(S2, sz), 0);
     contour_points(g, reshape(s2, sz), 4);
     0, pi/2];                                   % degenerate B = D
end

function Q = contour_points(g, F, level)
% Points [phi theta] of the contour F = level (no separators).
M = contourc(g, g, F, [level level]);
Q = zeros(0, 2);
k = 1;
while k < size(M, 2)
    n = M(2, k);
    Q = [Q; M(:, k+1:k+n).']; %#ok<AGROW>
    k = k + n + 1;
end
end

function m = sing_margin(q, Q)
% Distance [deg] of every row of q [rad] from the nearest point of Q [rad]
% (Euclidean in the (phi, theta) plane), computed in blocks to limit the memory.
qd = rad2deg(q);  Qd = rad2deg(Q);
m  = zeros(size(qd, 1), 1);
blk = 200;
for i = 1:blk:size(qd, 1)
    idx = i:min(i + blk - 1, size(qd, 1));
    d2  = (qd(idx, 1) - Qd(:, 1).').^2 + (qd(idx, 2) - Qd(:, 2).').^2;
    m(idx) = sqrt(min(d2, [], 2));
end
end
