function out_dir = pp_analyze_step(tests, ids, x_param, src, traj, zoom)
% PP_ANALYZE_STEP  KPIs of one tuning step (section 6a of pp_robot_tests.m), saved on disk.
%
% INPUTS
%   tests    struct array of the tests (pp_tests / pp_tests_c): .id .wn .zeta .ifac .p_obs
%   ids      ids of the runs of this step, e.g. {'T08','T09','T10','T11','T12'}
%   x_param  x axis of the figures: 'pobs', 'wn', 'zeta', 'ifac' or 'design'
%   src      'sim' (data/sim, Model_pp_obs) or 'lab' (data/lab, CNC_pp_obs)
%   traj     benchmark path (genera_traiettoria('prova_finale'))
%   zoom     'auto' or [t0 t1]: also the "Voltages zoom" figure (ringing), [] = none
% OUTPUT
%   out_dir  folder with table, ranking and figures (written by pp_tune_analyze)
%
% WHAT IT DOES
%   1. Newest saved run of every id in data/<src>/pole_placement (or data/<src>).
%   2. plot_runs: margins from the gains in each file + errors per speed level
%      -> runs_stats_<date>_<time>.txt (its figures are hidden and closed).
%   3. pp_tune_analyze on that file: Errors and Margins figures against x_param, table,
%      ranking, all saved in analysis_runs_stats_<...>/.
% pp_tune_analyze is a script that clears the workspace: here it runs inside this function,
% so the variables of pp_robot_tests are not touched.

if nargin < 6, zoom = []; end
here = fileparts(mfilename('fullpath'));                 % .../pole_placement/utils
root = fullfile(here, '..', '..', '..', '..');           % .../matlab
addpath(fullfile(root, 'scripts', 'plot'));
if strcmp(src, 'lab'), mdl = 'CNC_pp_obs'; else, mdl = 'Model_pp_obs'; end

%% 1. Files of the runs (newest file of each id)
runs = cell(numel(ids), 4);
for k = 1:numel(ids)
    d = [dir(fullfile(root, 'data', src, 'pole_placement', [mdl '_' ids{k} '_*.mat'])); ...
         dir(fullfile(root, 'data', src, [mdl '_' ids{k} '_*.mat']))];
    assert(~isempty(d), 'No saved %s run of %s: run it first.', src, ids{k});
    [~, j] = max([d.datenum]);
    t = tests(strcmp({tests.id}, ids{k}));
    assert(numel(t) == 1, '%s is not in the test list.', ids{k});
    runs(k, :) = {fullfile(d(j).folder, d(j).name), 'PP', sprintf('%s %s', ids{k}, src), ...
                  [t.wn, t.zeta, t.ifac, t.p_obs]};
    fprintf('%s (%s): %s\n', ids{k}, src, d(j).name);
end

%% 2. Stats file (figures of plot_runs hidden and closed: no graphics crash)
set(groot, 'DefaultFigureVisible', 'off');
plot_runs(runs, traj, 0, struct('write', true));
close(findobj('Type', 'figure', '-regexp', 'Name', 'along the path'));
st = dir(fullfile(fileparts(runs{1, 1}), 'runs_stats_*.txt'));
[~, j] = max([st.datenum]);
stats = fullfile(st(j).folder, st(j).name);

%% 3. Errors and Margins figures, table and ranking (saved by pp_tune_analyze)
% pp_tune_analyze clears every variable except a few names (T, traj, an_over, ...): what is
% needed after it is kept in T.
set(groot, 'DefaultFigureVisible', 'on');
T = struct('runs', {runs}, 'stats', stats, 'zoom', zoom);
an_over = struct('study_file', stats, 'pick', [], 'x_param', x_param, ...
                 'time_plot', false, 'time_zoom', []); %#ok<NASGU>
pp_tune_analyze
[p, n] = fileparts(T.stats);
out_dir = fullfile(p, ['analysis_' n]);

%% 4. Optional voltages zoom (ringing of the observer), saved in the same folder
if ~isempty(T.zoom)
    set(groot, 'DefaultFigureVisible', 'off');
    plot_runs(T.runs, traj, 0, struct('write', false, 'zoom', T.zoom));
    close(findobj('Type', 'figure', '-regexp', 'Name', 'along the path'));
    hz = findobj('Type', 'figure', 'Name', 'Voltages zoom');
    set(groot, 'DefaultFigureVisible', 'on');
    if ~isempty(hz)
        print(hz(1), fullfile(out_dir, 'Voltages_zoom.png'), '-dpng', '-r130');
        savefig(hz(1), fullfile(out_dir, 'Voltages_zoom.fig'));
        set(hz(1), 'Visible', 'on');
    end
end
set(groot, 'DefaultFigureVisible', 'on');
fprintf('Step saved in %s\n', out_dir);
end
