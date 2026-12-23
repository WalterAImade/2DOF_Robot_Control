function [x, y, vx, vy, ax, ay] = prova_finale(t)
% PROVA_FINALE  Tip path of the final test as a function of time (like the other path files).
%
%   [x, y, vx, vy, ax, ay] = prova_finale(t)
%   t [s]  ->  tip position x, y [m], speed vx, vy [m/s], acceleration ax, ay [m/s^2]
%
% THE PATH IS DEFINED ONCE, in genera_traiettoria.m (case 'prova_finale'): square, rhombus,
% circle and eight, 5 laps each at speed 1/5 ... 5/5 of the maximum, 47.5 s, from and to home
% (0.127, 0.127) m. This file only reads that table (sampled at Ts = 2 ms) and interpolates it,
% so check_trajectory.m and model_id/singularities_check.m can use the path as a function of
% time. To change the path (periods, shapes) edit genera_traiettoria.m: nothing here.
% The Simulink models do NOT call this file: they read the table traj_ref = traj.dati.
%
% QUERY (t < 0): the laps of the path, one "level" per lap
%   t = -1     : x = length of the path = Stop Time [s], y = start of the first lap,
%                vx = lap time of level 1, vy = speed of level 1 [laps/s],
%                ax = end of the last lap, ay = number of levels
%   t = -1 - i : level i: x = speed [laps/s] (= 1/lap time), y = start time [s], vx = end time [s],
%                vy = shape code (1 square, 2 circle, 3 rhombus, 4 eight)

persistent tr                       % table of the path, kept between the calls
if isempty(tr) || t == -1           % t = -1 starts a new use: read genera_traiettoria.m again
    tr = genera_traiettoria('prova_finale', 'verifica', false);
end

if t < 0
    F = tr.fasi;  F = F([F.giro] > 0);                      % the laps (phases with giro > 0)
    n = numel(F);
    if t == -1
        x = tr.durata;  y = F(1).t_ini;  vx = F(1).t_fin - F(1).t_ini;  vy = 1/F(1).periodo;
        ax = F(n).t_fin;  ay = n;
    else
        i = round(-1 - t);
        x = 1/F(i).periodo;  y = F(i).t_ini;  vx = F(i).t_fin;
        vy = find(strcmp({'quadrato', 'cerchio', 'rombo', 'otto'}, F(i).gruppo), 1);
        ax = 0;  ay = 0;
    end
    return
end

D = tr.dati;                                       % [t x y vx vy ax ay], uniform step Ts
u = (t - D(1, 1))/(D(2, 1) - D(1, 1)) + 1;         % row of the table (fractional)
i = min(max(floor(u), 1), size(D, 1) - 1);
w = min(max(u - i, 0), 1);                         % weight of the next row
r = (1 - w)*D(i, 2:7) + w*D(i + 1, 2:7);           % linear interpolation
x = r(1);  y = r(2);  vx = r(3);  vy = r(4);  ax = r(5);  ay = r(6);
end
