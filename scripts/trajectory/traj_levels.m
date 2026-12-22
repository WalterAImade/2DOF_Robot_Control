function [L, t_end] = traj_levels(tr)
% TRAJ_LEVELS  Laps of a path: L(i).speed [laps/s], .t0, .t1 [s], .code (1 square, 2 circle,
% 3 rhombus, 4 eight, 5 other). tr = struct of genera_traiettoria (laps from traj.fasi).
L = struct('speed', {}, 't0', {}, 't1', {}, 'code', {});
F = tr.fasi;  F = F([F.giro] > 0);  t_end = tr.durata;
names = {'quadrato', 'cerchio', 'rombo', 'otto'};
for i = 1:numel(F)
    c = find(strcmp(names, F(i).gruppo), 1);  if isempty(c), c = 5; end
    L(i) = struct('speed', 1/F(i).periodo, 't0', F(i).t_ini, 't1', F(i).t_fin, 'code', c);
end
end
