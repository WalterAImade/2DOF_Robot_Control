%% PID REPORT FIGURE - lab of 14/12: feedforward lead and friction compensator (PID wc 40 + FF)
% Output: report_figures/06_pid_control/pid_lead_fc_laps.pdf
here = fileparts(mfilename('fullpath'));
d = dir(fullfile(here, '..', '..', 'data', 'lab', 'pid', 'analysis', '*_wc40_FF_noLead_vs_wc40_FF_lead_vs_wc40_FF_lead_fc'));
an = fullfile(d(end).folder, d(end).name, 'laps.csv');      % written by compare_controllers
out_dir = fullfile(here, '..', '..', 'report_figures', '06_pid_control');
if ~isfolder(out_dir), mkdir(out_dir); end
set(groot, 'defaultTextInterpreter', 'latex', 'defaultAxesTickLabelInterpreter', 'latex', ...
    'defaultLegendInterpreter', 'latex', 'defaultAxesFontSize', 10);

T = readtable(an);
runs = {'wc40_FF_noLead', 'wc40_FF_lead', 'wc40_FF_lead_fc'};
names = {'FF', 'FF + lead', 'FF + lead + compensator'};
cols = [0.45 0.45 0.45; 0 0.447 0.741; 0.85 0.325 0.098];
q = {'trk_rms_mm', 'con_rms_mm'};
yl = {'tracking RMS [mm]', 'contour RMS [mm]'};
Y = zeros(5, 3, 2);  v = zeros(5, 1);
for i = 1:3
    S = T(endsWith(T.controller, runs{i}), :);
    for l = 1:5
        R = S(S.lap == l, :);                     % mean of the four shapes
        for j = 1:2, Y(l, i, j) = mean(R.(q{j})); end
        v(l) = mean(R.v_mean_mm_s);
    end
end

f = figure('Units', 'centimeters', 'Position', [2 2 16 6], 'Color', 'w');
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
lab = 'ab';
for j = 1:2
    ax = nexttile(tl);  hold(ax, 'on');
    b = bar(ax, 1:5, Y(:, :, j), 'grouped', 'EdgeColor', 'none');
    for i = 1:3, b(i).FaceColor = cols(i, :); end
    set(ax, 'XTick', 1:5, 'XTickLabel', compose('%.0f', v));
    xlabel(ax, 'mean speed of the lap [mm/s]');  ylabel(ax, yl{j});
    title(ax, sprintf('(%s)', lab(j)), 'FontWeight', 'normal');
    ylim(ax, [0 1.1*max(Y(:, :, j), [], 'all')]);
    grid(ax, 'on');  ax.GridAlpha = 0.25;  box(ax, 'on');
end
lg = legend(b, names, 'Orientation', 'horizontal');  lg.Layout.Tile = 'north';
exportgraphics(f, fullfile(out_dir, 'pid_lead_fc_laps.pdf'), 'ContentType', 'vector');

% numbers for the text
for j = 1:2
    fprintf('%-14s', q{j});  fprintf(' %6.3f', Y(:, :, j));  fprintf('\n');
end
