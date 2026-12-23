%% PP_TUNE_ANALYZE - plot the designs of a report against the parameter you changed and rank them
%
% WHAT IT DOES
%   1. Reads a report written by plot_runs.m (data/<sim|lab>/runs_stats_<date>_<time>.txt, any
%      saved runs: robot or simulation, PP or PID). For every design: parameters, requirement
%      values (both motors), errors (whole run, per speed level).
%   2. Keeps the designs you choose (pick, section 1).
%   3. Prints one table and draws three figures, with the parameter that changes between the
%      chosen designs on the x axis (observer factor, wn, zeta or ifac):
%        Errors    contour and tracking error, RMS and max, whole run and per speed level
%        Margins   PM, Ms, wc, predicted chatter, observer pole, measured HF voltage
%        Along the run (plot_runs.m, only if the .mat run files still exist):
%                  tracking + contour error in one figure, the two voltages in another,
%                  each shape (circle, square, rhombus, eight) highlighted
%   4. Ranks the designs (section 6):
%        FREQUENCY DOMAIN  among the designs that meet all the requirements, the most robust
%                          for its bandwidth: Jf = mean(PM_lim/PM, Ms/Ms_lim, wc_lim/wc, chat/chat_lim)
%                          (each term = 1 at the limit, smaller = better)
%        TIME DOMAIN       Jt = mean(conRMS/best conRMS, tipRMS/best tipRMS) (1 = best of both)
%                          plus the best contour max, best slow laps, best fast laps
%        COMPROMISE        smallest Jf/min(Jf) + Jt/min(Jt) among the designs that meet all
%        A design with a measured HF voltage > 1.5x the lowest one (and > 0.1 V) is flagged.
%   5. Saves the table, the ranking and the figures in <report folder>/analysis_<report name>/.
%
% HOW TO READ THE ERRORS
%   tracking  |p - p_des| at the same instant: includes the lag ALONG the path
%   contour   distance of the tip from the desired PATH: only the shape error (what the pen draws)
%   level 1   slow laps: the voltage is mostly friction, the error is made at the reversals
%             -> friction feedforward and SLOW poles (integral lambda, slow pole of the pair)
%   last      fast laps: the error is a lag -> BANDWIDTH (wn, fast pole), limited by the delay
%
% A report without error lines (written by an old version) shows NaN errors: write it again
% with plot_runs.m.
%
% STEP OF pp_robot_tests.m (section 6a): with step_ids (settings below, given in an_over) the
% report is built here from the newest saved run of every id: plot_runs.m writes the margins
% and the errors of the runs in a runs_stats_<date>_<time>.txt, which is then analysed as in
% steps 1-5 above. Table, ranking and figures go to analysis_runs_stats_<...>/ (folder in
% pp_out_dir); with step_zoom the figure "Voltages zoom" is saved there too.

% keep the lab-session variables (the same ones pole_place.m keeps, so a step analysed in the
% middle of pp_robot_tests.m does not break the next run) and an_over (settings given from
% outside)
clearvars -except T fl fs root mdl ff_on fc_on d_amp_3165 d_amp_3166 d_time T_ff run_label traj traj_ref an_over pp_*
clc; close all
this     = fileparts(mfilename('fullpath'));                       % .../pole_placement
addpath(fullfile(this, '..', '..', 'trajectory'), ...      % genera_traiettoria.m
        fullfile(this, '..', '..', 'plot'));                  % plot_runs.m
data_dir = fullfile(this, '..', '..', '..', 'data');               % .../data (sim, lab)

%% 1. Settings (the only lines to change)
study_file = '';            % report to read (name or path); '' = the newest runs_stats_*.txt
pick       = [];            % designs to keep (numbers in the report); [] = all
x_param    = 'design';
time_plot  = false;    % true: errors and voltages along the run, from the .mat files (if present)
time_zoom  = [];       % with time_plot: extra figure "Voltages zoom" (every sample, both motors)
                       % in a short window, where ringing is visible: [t0 t1] in s, or 'auto' =
                       % first 1.5 s of the fastest laps of the first shape; [] = no zoom.
                       % Use few designs (2-4): the curves overlap.
t_skip     = 0;    % [s]  start of the analysis of the time plots (time_plot)

% one step of pp_robot_tests.m (given in an_over, never edited here); step_ids = {} : no step
step_ids   = {};      % ids of the runs of the step, e.g. {'T08', 'T09', 'T10'}
step_tests = [];      % struct array of the tests (pp_all of pp_robot_tests.m): .id .wn .zeta .ifac .p_obs
step_src   = 'sim';   % 'sim' (data/sim, Model_pp_obs) or 'lab' (data/lab, CNC_pp_obs)
step_traj  = [];      % benchmark path, genera_traiettoria('prova_finale')
step_zoom  = [];      % [] none, 'auto' or [t0 t1] [s]: also the figure "Voltages zoom" (ringing)

% settings given from the command window (pp_robot_session.txt): they replace the lines
% above, e.g.  an_over = struct('study_file', '', 'x_param', 'pobs', 'time_plot', true);
if exist('an_over', 'var') && isstruct(an_over)
    f = fieldnames(an_over);
    for i = 1:numel(f), eval([f{i} ' = an_over.(f{i});']); end
    clear an_over f i                     % used once
end

%% 1b. Step of pp_robot_tests.m: the report is made from the saved runs
if ~isempty(step_ids)
    [step_runs, study_file] = run_stats(step_tests, step_ids, step_src, step_traj, data_dir);
    pick = [];  time_plot = false;  time_zoom = [];
end

%% 2. Read the report
rep_file = find_report(study_file, data_dir);
rep_dir  = fileparts(rep_file);
txt = splitlines(fileread(rep_file));
tok = regexp(strjoin(txt, newline), 'path (\w+),', 'tokens', 'once');
assert(~isempty(tok), 'No "path <name>," in the report: write it again with plot_runs.m.');
evalc('ptraj = genera_traiettoria(tok{1});');                % path of genera_traiettoria
D = read_report(txt);
fprintf('Report %s: %d designs\n', rep_file, numel(D));

%% 3. Choose the designs
if isempty(pick)
    sel = 1:numel(D);
elseif isnumeric(pick)
    sel = find(ismember([D.num], pick));
else
    sel = find(ismember({D.label}, pick));
end
assert(~isempty(sel), 'None of the designs in "pick" is in the report.');
D = D(sel);

% run files: full path (runs_stats) or name in data/sim, data/lab ('' if not found)
for k = 1:numel(D), D(k).file = run_path(D(k).file, rep_dir, data_dir); end
% errors missing in the report (old versions): they stay NaN in the tables
if any(arrayfun(@(d) isnan(d.all(1)), D))
    warning('Some designs have no error lines: write the report again with plot_runs.m.');
end

%% 4. x axis: the parameter that changes between the chosen designs
P = [[D.obs]; [D.wn]; [D.zeta]; [D.ifac]; [D.pobs]].';
names = {'obs', 'wn', 'zeta', 'ifac', 'pobs'};
xlab  = {'observer factor (x fastest controller pole)', 'wn [rad/s]', 'zeta [-]', 'ifac [-]', ...
         'observer pole [rad/s]'};
if strcmp(x_param, 'auto')
    vr = max(P, [], 1) - min(P, [], 1) > 1e-6*max(abs(P), [], 1);   % columns that change
    % when wn, zeta or ifac change, the observer columns only follow them (fixed factor ->
    % pole moves; fixed pole -> factor moves): they are not the parameter you changed
    if any(vr(2:4)), vr([1 5]) = false; elseif vr(1), vr(5) = false; end
    % step 3: every design has its own zeta and wn only follows it (wn re-solved for the same wc)
    if vr(2) && vr(3) && ~vr(4) && numel(unique(P(:, 3))) == size(P, 1), vr(2) = false; end
    varies = find(vr);
    if numel(varies) == 1, x_param = names{varies}; else, x_param = 'design'; end
end
if strcmp(x_param, 'design')
    x = 1:numel(D);  xl = 'design';
else
    c = strcmp(names, x_param);
    x = P(:, c).';  xl = xlab{c};
end
[x, o] = sort(x);  D = D(o);

%% 5. Table
[~, rep_name] = fileparts(rep_file);
out_dir = fullfile(rep_dir, ['analysis_' rep_name]);
if ~isfolder(out_dir), mkdir(out_dir); end
diary(fullfile(out_dir, 'analysis.txt'));  diary on
fprintf('\n%-3s %-26s %6s %5s %11s %6s %5s | %7s %7s %7s %7s %6s | %s\n', '#', 'design', 'PM', ...
        'Ms', 'wc', 'chat', 'p_obs', 'conRMS', 'conMax', 'tipRMS', 'tipMax', 'HF', 'requirements');
fprintf('%-3s %-26s %6s %5s %11s %6s %5s | %7s %7s %7s %7s %6s |\n', '', '', '[deg]', '[-]', ...
        '[rad/s]', '[V]', '[r/s]', '[mm]', '[mm]', '[mm]', '[mm]', '[V]');
for k = 1:numel(D)
    fprintf('%-3d %-26s %6.1f %5.2f %5.1f-%-5.1f %6.3f %5.0f | %7.3f %7.3f %7.3f %7.3f %6.3f | %s\n', ...
            D(k).num, D(k).label, D(k).PM, D(k).Ms, D(k).wc, D(k).chat, D(k).pobs, ...
            D(k).all, D(k).hf, D(k).verdict);
end
nl = max(arrayfun(@(d) size(d.lev, 1), D));
if nl > 0
    fprintf('\nContour RMS [mm] by speed level (1 = slow laps: friction; %d = fast laps: bandwidth)\n', nl);
    for k = 1:numel(D)
        v = nan(1, nl);  v(1:size(D(k).lev, 1)) = D(k).lev(:, 1);
        fprintf('%-3d %-26s %s\n', D(k).num, D(k).label, sprintf(' %7.3f', v));
    end
end

%% 6. Ranking: best controller in the frequency domain and in the time domain
ok = cellfun(@(v) strcmp(v, 'all met'), {D.verdict});           % all requirements met
Jf = mean([[D.lim_PM]./[D.PM]; [D.Ms]./[D.lim_Ms]; [D.lim_wc]./[D.wc_hi]; [D.chat]./[D.lim_chat]], 1, 'omitnan');
A  = reshape([D.all], 4, []);                                    % rows: conRMS conMax tipRMS tipMax
Jt = mean([A(1, :)/min(A(1, :)); A(3, :)/min(A(3, :))], 1);
lev1 = arrayfun(@(d) level_value(d, 1, 1), D);                  % contour RMS, slow laps
levN = arrayfun(@(d) level_value(d, max(nl, 1), 1), D);                 % contour RMS, fast laps
hf   = [D.hf];
noisy = hf > 1.5*min(hf) & hf > 0.1;
fprintf('\nRANKING  (Jf: frequency domain, 1 = at the limits, lower = more robust;  Jt: time domain, 1 = best)\n');
fprintf('%-3s %-26s %6s %6s %-9s %s\n', '#', 'design', 'Jf', 'Jt', 'req.', 'notes');
[~, o] = sort(Jt);
for k = o
    if ok(k), r = 'met'; else, r = 'NOT met'; end
    if noisy(k), nt = sprintf('HF %.3f V: voltage noise, check ringing', hf(k)); else, nt = ''; end
    fprintf('%-3d %-26s %6.3f %6.3f %-9s %s\n', D(k).num, D(k).label, Jf(k), Jt(k), r, nt);
end
best('frequency domain (min Jf, requirements met)', Jf, ok, D);
best('time domain      (min Jt: contour + tracking RMS)', Jt, true(size(Jt)), D);
best('contour max      (worst point of the drawing)', A(2, :), true(size(Jt)), D);
best('slow laps        (contour RMS level 1: friction)', lev1, true(size(Jt)), D);
best('fast laps        (contour RMS last level: bandwidth)', levN, true(size(Jt)), D);
if any(ok)
    best('compromise       (min Jf/min + Jt/min, requirements met)', Jf/min(Jf(ok)) + Jt/min(Jt), ok, D);
end
diary off

%% 7. Figure: errors (whole run and one line per speed level)
lc = interp1([0 0.5 1], [0.35 0.65 1.0; 0.95 0.65 0.10; 0.65 0.05 0.10], linspace(0, 1, max(nl, 2)));
q  = {'contour RMS [mm]', 'contour max [mm]', 'tracking RMS [mm]', 'tracking max [mm]'};
hE = figure('Name', 'Errors', 'Color', 'w', 'Position', [40 60 1100 750]);
for i = 1:4
    subplot(2, 2, i);  hold on;  grid on;  box on;
    all_i = arrayfun(@(d) d.all(i), D);
    plot(x, all_i, 'k-o', 'LineWidth', 2, 'MarkerFaceColor', 'k', 'DisplayName', 'whole run');
    for j = 1:nl
        v = arrayfun(@(d) level_value(d, j, i), D);
        plot(x, v, '-s', 'Color', lc(j, :), 'LineWidth', 1.2, 'DisplayName', level_name(j, nl));
    end
    xlabel(xl);  ylabel(q{i});  title(q{i});
    yl = ylim;  ylim([0 yl(2)]);
    if strcmp(x_param, 'design'), set(gca, 'XTick', x, 'XTickLabel', {D.label}, 'XTickLabelRotation', 30); end
    if i == 1, legend('Location', 'best'); end
end
sgtitle(sprintf('Trajectory errors  (%s)', strrep(rep_name, '_', '\_')));

%% 8. Figure: margins (worst motor) and measured chatter
hM = figure('Name', 'Margins', 'Color', 'w', 'Position', [80 60 1200 700]);
mq = {'PM',    'phase margin [deg] (min of motors)',              'lim_PM',   '>=';
      'Ms',    'Ms [-] (max of motors)',                          'lim_Ms',   '<=';
      'wc_hi', 'crossover wc [rad/s] (max of motors)',            'lim_wc',   '<=';
      'chat',  'predicted chatter [V/count] (max of motors)',     'lim_chat', '<=';
      'pobs',  'fastest observer pole [rad/s]',                   '',         '';
      'hf',    'measured voltage above 20 Hz [V]',                '',         ''};
for i = 1:size(mq, 1)
    subplot(2, 3, i);  hold on;  grid on;  box on;
    v = [D.(mq{i, 1})];
    plot(x, v, 'b-o', 'LineWidth', 1.5, 'MarkerFaceColor', 'b');
    if ~isempty(mq{i, 3}) && ~isnan(D(1).(mq{i, 3}))
        yline(D(1).(mq{i, 3}), 'r--', ['limit ' mq{i, 4} ' ' num2str(D(1).(mq{i, 3}))]);
    end
    if strcmp(mq{i, 1}, 'pobs'), yline(200, 'm:', '~200 rad/s: ringing on the robot'); end
    xlabel(xl);  title(mq{i, 2});
    if strcmp(x_param, 'design'), set(gca, 'XTick', x, 'XTickLabel', [D.num]); end
end
sgtitle('Margins with the 4.5 ms delay and measured chatter');

%% 9. Figures along the run: errors and voltages, shapes highlighted (needs the .mat files)
% plot_runs.m (scripts/plot) draws tracking + contour error in one figure and the two
% voltages in another, with a shaded band for each shape and a line at each speed level.
figs = {hE, hM};
if time_plot
    have = arrayfun(@(d) ~isempty(d.file), D);
    if any(have)
        plot_runs([{D(have).file}.', {D(have).type}.', {D(have).label}.'], ptraj, t_skip, ...
                  struct('write', false, 'zoom', time_zoom));
        figs = [figs, {findobj('Type', 'figure', 'Name', 'Errors along the path'), ...
                       findobj('Type', 'figure', 'Name', 'Voltages along the path'), ...
                       findobj('Type', 'figure', 'Name', 'Voltages zoom')}];
    else
        fprintf('Time plots skipped: no .mat run file of these designs in data/sim or data/lab.\n');
    end
end
figs = [figs{:}];                         % one array of figure handles
figs = figs(isgraphics(figs, 'figure'));  % skip figures closed or deleted meanwhile
for k = 1:numel(figs)
    name = regexprep(get(figs(k), 'Name'), '\s+', '_');
    try                                   % long runs: lower resolution if memory is short
        print(figs(k), fullfile(out_dir, [name '.png']), '-dpng', '-r130');
    catch
        try
            print(figs(k), fullfile(out_dir, [name '.png']), '-dpng', '-r80');
        catch err
            warning('Figure "%s" not saved: %s', name, err.message);
        end
    end
end
fprintf('\nTable and figures saved in %s\n', out_dir);
pp_out_dir = out_dir;                     % read by pp_robot_tests.m
if ~isempty(step_ids) && ~isempty(step_zoom)
    run_zoom(step_runs, step_traj, step_zoom, out_dir);
end


%% ---------------- local functions ----------------
function D = read_report(txt)
% One struct per design block "==== NN label (...)" of the report (written by plot_runs.m).
D = struct('num', {}, 'label', {}, 'wn', {}, 'zeta', {}, 'ifac', {}, 'obs', {}, 'pobs', {}, ...
           'PM', {}, 'Ms', {}, 'wc', {}, 'wc_hi', {}, 'chat', {}, 'lim_PM', {}, 'lim_Ms', {}, ...
           'lim_wc', {}, 'lim_chat', {}, 'verdict', {}, 'file', {}, 'all', {}, 'hf', {}, 'lev', {}, ...
           'type', {});
num = '[-+\d.eEInfNa]+';                                   % a number, Inf or NaN
for i = 1:numel(txt)
    h = regexp(txt{i}, ['^==== (\d+)\s+(.+?)\s+\(wn (' num ') rad/s, zeta (' num '), lambda = (' ...
               num ') x .*observer (\S+)x = \[([^\]]*)\]'], 'tokens', 'once');
    if ~isempty(h)                                        % start of a new design
        p = abs(str2num(h{7})); %#ok<ST2NM>                % observer poles [rad/s]
        if isempty(p), p = NaN; end                         % PID: no observer
        D(end+1) = struct('num', str2double(h{1}), 'label', h{2}, 'wn', str2double(h{3}), ...
                   'zeta', str2double(h{4}), 'ifac', str2double(h{5}), ...
                   'obs', str2double(regexprep(h{6}, '-.*', '')), 'pobs', max(p), ...
                   'PM', NaN, 'Ms', NaN, 'wc', [NaN NaN], 'wc_hi', NaN, 'chat', NaN, ...
                   'lim_PM', NaN, 'lim_Ms', NaN, 'lim_wc', NaN, 'lim_chat', NaN, 'verdict', '', ...
                   'file', '', 'all', nan(1, 4), 'hf', NaN, 'lev', zeros(0, 4), 'type', 'PP'); %#ok<AGROW>
        continue
    end
    if isempty(D), continue; end
    r = regexp(txt{i}, ['^\s+(\S.*?\])\s+(>=|<=) (' num ')\s+(' num ')\*?\s+(' num ')\*?\s*$'], ...
               'tokens', 'once');                          % requirement: name, limit, 2 motors
    if ~isempty(r)
        lim = str2double(r{3});  v = [str2double(r{4}), str2double(r{5})];
        if startsWith(r{1}, 'phase margin'), D(end).PM   = min(v);  D(end).lim_PM   = lim; end
        if startsWith(r{1}, 'Ms'),           D(end).Ms   = max(v);  D(end).lim_Ms   = lim; end
        if startsWith(r{1}, 'chatter'),      D(end).chat = max(v);  D(end).lim_chat = lim; end
        if startsWith(r{1}, 'crossover')
            D(end).wc = v;  D(end).wc_hi = max(v);  D(end).lim_wc = lim;
        end
        continue
    end
    t = regexp(txt{i}, 'result: (.*)$', 'tokens', 'once');
    if ~isempty(t), D(end).verdict = t{1}; continue; end
    t = regexp(txt{i}, '^\s+type (\w+),', 'tokens', 'once');      % runs_stats: PP or PID
    if ~isempty(t), D(end).type = t{1}; continue; end
    t = regexp(txt{i}, 'run file\(s\): (.+?\.mat)', 'tokens', 'once');   % name or full path
    if ~isempty(t), D(end).file = t{1}; continue; end
    % 5 tokens: 'all' or 'level N', then con RMS, con max, tip RMS, tip max
    % (no nested group: MATLAB drops an unmatched nested token, so the count would change)
    e = regexp(txt{i}, ['errors (all|level \d+)\s*: con RMS (' num ') max (' num ') \| tip RMS (' ...
               num ') max (' num ')'], 'tokens', 'once');
    if ~isempty(e)
        v = str2double(e(2:5));
        if strcmp(e{1}, 'all')
            D(end).all = v;
            hf = regexp(txt{i}, ['HF (' num ') V'], 'tokens', 'once');
            if ~isempty(hf), D(end).hf = str2double(hf{1}); end
        else
            D(end).lev(sscanf(e{1}, 'level %d'), :) = v;
        end
    end
end
end

function f = find_report(name, data_dir)
% full path of the report: given name / path, or the newest runs_stats_* report
if ~isempty(name)
    for c = {name, fullfile(data_dir, 'sim', name), fullfile(data_dir, 'lab', name)}
        if isfile(c{1}), f = c{1}; return; end
    end
    error('Report not found: %s', name);
end
d = [dir(fullfile(data_dir, 'sim', 'runs_stats_*.txt')); dir(fullfile(data_dir, 'lab', 'runs_stats_*.txt'))];
assert(~isempty(d), 'No runs_stats_*.txt in %s (sim, lab)', data_dir);
[~, newest] = max([d.datenum]);
f = fullfile(d(newest).folder, d(newest).name);
end

function f = run_path(name, rep_dir, data_dir)
% full path of a run file ('' if it does not exist any more)
f = '';
if isempty(name), return; end
for c = {name, fullfile(rep_dir, name), fullfile(data_dir, 'sim', name), fullfile(data_dir, 'lab', name)}
    if isfile(c{1}), f = c{1}; return; end
end
end

function best(what, J, ok, D)
% print the design with the smallest J among the allowed ones (ok)
J(~ok | isnan(J)) = Inf;
[v, k] = min(J);
if isinf(v), fprintf('  best %s: none\n', what); return; end
fprintf('  best %s: #%d %s  (%.3f)\n', what, D(k).num, D(k).label, v);
end

function v = level_value(d, j, i)
% value i (1 con RMS, 2 con max, 3 tip RMS, 4 tip max) of speed level j, NaN if missing
if size(d.lev, 1) >= j, v = d.lev(j, i); else, v = NaN; end
end

function s = level_name(j, n)
% legend name of speed level j out of n
if j == 1, s = 'level 1 (slow laps)';
elseif j == n, s = sprintf('level %d (fast laps)', j);
else, s = sprintf('level %d', j);
end
end


function [runs, stats] = run_stats(tests, ids, src, traj, data_dir)
% Newest saved run of every id (data/<src>/pole_placement or data/<src>) and the report
% runs_stats_<date>_<time>.txt that plot_runs writes next to them (its figures are hidden and
% closed). runs: {file, type, label, [wn zeta ifac p_obs]} of every run (the input of plot_runs).
if strcmp(src, 'lab'), model = 'CNC_pp_obs'; else, model = 'Model_pp_obs'; end
runs = cell(numel(ids), 4);
for k = 1:numel(ids)
    d = [dir(fullfile(data_dir, src, 'pole_placement', [model '_' ids{k} '_*.mat'])); ...
         dir(fullfile(data_dir, src, [model '_' ids{k} '_*.mat']))];
    assert(~isempty(d), 'No saved %s run of %s: run it first.', src, ids{k});
    [~, j] = max([d.datenum]);
    t = tests(strcmp({tests.id}, ids{k}));
    assert(numel(t) == 1, '%s is not in the test list.', ids{k});
    runs(k, :) = {fullfile(d(j).folder, d(j).name), 'PP', sprintf('%s %s', ids{k}, src), ...
                  [t.wn, t.zeta, t.ifac, t.p_obs]};
    fprintf('%s (%s): %s\n', ids{k}, src, d(j).name);
end
vis = get(groot, 'DefaultFigureVisible');
restore = onCleanup(@() set(groot, 'DefaultFigureVisible', vis)); %#ok<NASGU>
set(groot, 'DefaultFigureVisible', 'off');
plot_runs(runs, traj, 0, struct('write', true));
close(findobj('Type', 'figure', '-regexp', 'Name', 'along the path'));
st = dir(fullfile(fileparts(runs{1, 1}), 'runs_stats_*.txt'));
[~, j] = max([st.datenum]);
stats = fullfile(st(j).folder, st(j).name);
end

function run_zoom(runs, traj, zoom, out_dir)
% Figure "Voltages zoom" (ringing of the observer) of the runs of a step, saved in out_dir.
vis = get(groot, 'DefaultFigureVisible');
restore = onCleanup(@() set(groot, 'DefaultFigureVisible', vis)); %#ok<NASGU>
set(groot, 'DefaultFigureVisible', 'off');
plot_runs(runs, traj, 0, struct('write', false, 'zoom', zoom));
close(findobj('Type', 'figure', '-regexp', 'Name', 'along the path'));
hz = findobj('Type', 'figure', 'Name', 'Voltages zoom');
if ~isempty(hz)
    print(hz(1), fullfile(out_dir, 'Voltages_zoom.png'), '-dpng', '-r130');
    savefig(hz(1), fullfile(out_dir, 'Voltages_zoom.fig'));
    set(hz(1), 'Visible', 'on');
end
end
