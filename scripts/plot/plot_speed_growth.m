function T = plot_speed_growth(files, labels, out_name)
% PLOT_SPEED_GROWTH  How the error of one design grows with the speed, for every shape of the
%                    benchmark path, robot against model.
%
% HOW TO USE
%   files  = {'CNC_pp_obs_T16_20261214_164220.mat', 'Model_pp_obs_T16_<date>_<time>.mat'};
%   labels = {'robot', 'model'};
%   plot_speed_growth(files, labels, 'pp_T16')
%   (name only, or full path: files are searched in data/, data/lab, data/sim and their
%    pole_placement subfolders)
%
% WHAT IT DOES
%   The indices per lap come from compare_controllers.m (same contour error, same laps), so
%   they are the same numbers as the "Performance per lap" figure. Here only the two that
%   describe the drawing are kept, in one compact figure:
%     row 1  contour error RMS of every lap   [mm]   (shape error, delay not counted)
%     row 2  contour error max of every lap   [mm]   (worst point of the drawing)
%   columns: one per shape (square, rhombus, circle, eight); x axis: mean speed of the pen
%   on the lap [mm/s] (5 laps per shape, from slow to fast). Robot solid, model dashed.
%   Lap 1-2 = slow (friction, integral), laps 4-5 = fast (bandwidth, voltage limit).
%
% OUTPUT (data/<lab|sim>/analysis/speed_growth_<out_name>/): figure .png/.fig and laps.csv
%   T   table, one row per run, shape and lap

if nargin < 3 || isempty(out_name), out_name = datestr(now, 'yyyy-mm-dd_HHMM'); end %#ok<TNOW1,DATST>
here = fileparts(mfilename('fullpath'));                 % .../scripts/plot
data = fullfile(here, '..', '..', 'data');
for k = 1:numel(files), files{k} = find_run(files{k}, data); end

%% 1. Indices per lap (compare_controllers, its figures closed)
before = findall(groot, 'Type', 'figure');
R = compare_controllers(files, 'save', false);
close(setdiff(findall(groot, 'Type', 'figure'), before));
L = R.laps;
run_label = {R.runs.label};              % labels used inside L, same order as files
groups = R.groups;

%% 2. Figure
style = {'-o', '--s', ':^', '-.d'};
col   = [0.12 0.31 0.61; 0.85 0.51 0.17; 0.30 0.60 0.30; 0.50 0.30 0.65];
q = {'con_rms_mm', 'contour error RMS [mm]'; 'con_max_mm', 'contour error max [mm]'};
h = figure('Name', 'Error against speed', 'Color', 'w', 'Position', [60 80 300*numel(groups) 520]);
for qi = 1:2
    for gi = 1:numel(groups)
        subplot(2, numel(groups), (qi-1)*numel(groups) + gi);  hold on;  grid on;  box on;
        for k = 1:numel(files)
            sel = strcmp({L.group}, groups{gi}) & strcmp({L.controller}, run_label{k});
            v = [L(sel).v_mean_mm_s];  y = [L(sel).(q{qi, 1})];
            [v, o] = sort(v);
            c = col(1 + mod(k-1, size(col, 1)), :);
            plot(v, y(o), style{1 + mod(k-1, numel(style))}, 'Color', c, 'MarkerFaceColor', c, ...
                 'LineWidth', 1.4, 'MarkerSize', 5, 'DisplayName', labels{k});
        end
        yl = ylim;  ylim([0 yl(2)]);
        if qi == 1, title([upper(groups{gi}(1)) groups{gi}(2:end)]); end
        if gi == 1, ylabel(q{qi, 2}); end
        if qi == 2, xlabel('mean pen speed on the lap [mm/s]'); end
        if qi == 1 && gi == 1, legend('Location', 'northwest'); end
    end
end

%% 3. Table and save
rows = {};
for k = 1:numel(files)
    for i = find(strcmp({L.controller}, run_label{k}))
        rows(end+1, :) = {labels{k}, L(i).group, L(i).lap, L(i).period_s, L(i).v_mean_mm_s, ...
                          L(i).con_rms_mm, L(i).con_max_mm, L(i).trk_rms_mm, L(i).u_max_V}; %#ok<AGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'run', 'shape', 'lap', 'period_s', 'v_mean_mm_s', ...
               'con_rms_mm', 'con_max_mm', 'trk_rms_mm', 'u_max_V'});
disp(T);
if contains(files{1}, [filesep 'lab' filesep]), sub = 'lab'; else, sub = 'sim'; end
out = fullfile(data, sub, 'analysis', ['speed_growth_' out_name]);
if ~isfolder(out), mkdir(out); end
print(h, fullfile(out, 'error_vs_speed.png'), '-dpng', '-r150');
savefig(h, fullfile(out, 'error_vs_speed.fig'));
writetable(T, fullfile(out, 'laps.csv'));
fprintf('Saved in %s\n', out);
if nargout == 0, clear T; end
end

function f = find_run(name, data)
% full path of a run file: as given, or in data/, data/<lab|sim>, data/<lab|sim>/pole_placement
cand = {name, fullfile(data, name), fullfile(data, 'lab', name), fullfile(data, 'sim', name), ...
        fullfile(data, 'lab', 'pole_placement', name), fullfile(data, 'sim', 'pole_placement', name)};
for i = 1:numel(cand)
    if isfile(cand{i}), f = char(java.io.File(cand{i}).getCanonicalPath()); return; end
end
error('Run file not found: %s', name);
end
