%% POLE PLACEMENT TESTS - simulation and robot (one section at a time, Ctrl+Enter)
% TUNING IN SEQUENCE (real poles), the SAME designs that were run on the robot on 14 Dec 2026
% (values read from the gains saved in data/lab/pole_placement, so model and robot runs match):
%   step 1  T00-T07  observer p_obs  200 / 100 / 183 / 220 / 257 / 440 / 300 / 350  (wn 27.9)
%   step 2  T08-T12  wn              20 / 26 / 28 / 30 / 38      (p_obs 220, zeta 1.5, ifac 0.25)
%   step 3  T13 T14 T16  zeta        2.0 / 1.6 / 1.35  (+ T10 = 1.5), wn re-solved on the robot
%   step 4  T18-T20  ifac            0.05 / 0.20 / 0.30 (+ T10 = 0.25), around zeta 1.5 (as run
%                                    on the robot), wn re-solved on the robot
% COMPLEX PAIR (simulation only, section 1C + SC): K01-K06, zeta < 1, same crossover as step 2.
% ORDER IN SIMULATION: 0 -> 1 -> 1b -> S (all real-pole tests) -> 1C -> SC (complex pair)
%                      -> 6a (KPIs of every step, sim and lab, saved) -> 6b (error vs speed).
% ROBOT: pp_mode = 'robot', sections 0, 1, then for every test 2, 3, 4, 4a, 5.
% REMOVE FF: on the robot (14 Dec) the "REMOVE FF" sum of the observer input was '+|-'
% (wrong: the friction compensation is counted twice in the observer input instead of being
% removed, see section 1b). Section 1b sets the model the same way, so that the model runs
% can be compared with the robot runs.

%% 0. Start of the session (once)
pp_mode = 'sim';                          % 'sim' = Model_pp_obs, 'robot' = CNC_pp_obs
% pp_mdl, not mdl: validate_controllers (a script) uses mdl for its own results
if strcmp(pp_mode, 'robot'), pp_mdl = 'CNC_pp_obs'; pp_sub = 'lab';
else,                        pp_mdl = 'Model_pp_obs'; pp_sub = 'sim'; end
pp_root = char(java.io.File(fullfile(fileparts(matlab.desktop.editor.getActiveFilename), ...
                                     '..', '..', '..')).getCanonicalPath());   % .../matlab
addpath(fullfile(pp_root, 'scripts'));    % setup.m, parameters.m
if isfile(fullfile(pp_root, 'data', 'lqg', 'kf_lab.mat'))
    setup                                 % all three models (answer s for 'sim', c for 'robot')
else
    % setup.m also prepares the LQG model and stops without data/lqg/kf_lab.mat: here only
    % what pole placement needs (same steps as setup.m for one model)
    fprintf('data/lqg/kf_lab.mat not found: setup.m skipped, %s only.\n', pp_mdl);
    addpath(fullfile(pp_root, 'slx'));
    addpath(genpath(fullfile(pp_root, 'scripts', 'trajectory')));
    addpath(genpath(fullfile(pp_root, 'scripts', 'control')));
    addpath(fullfile(pp_root, 'scripts', 'plot'));
    addpath(fullfile(pp_root, 'scripts', 'setup_tools'));
    traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
    load_system(pp_mdl);
    clear(get_param(pp_mdl, 'ModelWorkspace'));         % values only from the base workspace
    set_param(pp_mdl, 'StopTime', num2str(traj.durata));
    setup_info = struct('root', pp_root);
end
ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5; run_label = '';
root = setup_info.root;                   % repository root
fl = @(t) fullfile(root, 'data', pp_sub, [t '.mat']);   % saved run (data/sim or data/lab)
T  = struct();                            % tags of the saved runs, by label (T.T00, ...)
pp_used = struct();                       % values really used by each test (wn re-solved)

%% 1. Test list, real poles: the robot designs of 14 Dec (explicit values, no NaN)
% wn   [rad/s] speed of the controller pair      zeta [-] damping of the pair (> 1: real poles)
% ifac [-]     integral pole = ifac*zeta*wn      p_obs [rad/s] observer poles (both motors)
% Names start with pp_: pole_place.m clears every other variable.
% pp_fix: values chosen by the sequence; used only by tests with NaN (the complex pair, 1C):
%   wn 28 with zeta0 1.5, ifac0 0.25 fixes the crossover (wc ~ 38 rad/s) of the whole tuning.
pp_fix = struct('p_obs', 220, 'wn', 28, 'zeta', 1.35, 'ifac', 0.25, 'zeta0', 1.5, 'ifac0', 0.25);
pp_tests = struct( ...
  'id',    {'T00', 'T01', 'T02', 'T03', 'T04', 'T05', 'T06', 'T07', 'T08', 'T09', 'T10', 'T11', 'T12', 'T13', 'T14', 'T16', 'T18', 'T19', 'T20'}, ...
  'wn',    {27.9 , 27.9 , 27.9 , 27.9 , 27.9 , 27.9 , 27.9 , 27.9 , 20   , 26   , 28   , 30   , 38   , 22.50, 26.68, 29.86, 33.92, 29.18, 26.76}, ...
  'zeta',  {1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 1.5  , 2.0  , 1.6  , 1.35 , 1.5  , 1.5  , 1.5  }, ...
  'ifac',  {0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.25 , 0.05 , 0.20 , 0.30 }, ...
  'p_obs', {200  , 100  , 183  , 220  , 257  , 440  , 300  , 350  , 220  , 220  , 220  , 220  , 220  , 220  , 220  , 220  , 220  , 220  , 220  }, ...
  'desc',  {'B0 reference, observer 200', 'step 1, obs 100', 'step 1, obs 183', 'step 1, obs 220 (chosen)', ...
            'step 1, obs 257', 'step 1, obs 440 (ringing)', 'step 1, obs 300', 'step 1, obs 350', ...
            'step 2, wn 20', 'step 2, wn 26', 'step 2, wn 28 (chosen)', 'step 2, wn 30', 'step 2, wn 38', ...
            'step 3, zeta 2.0', 'step 3, zeta 1.6', 'step 3, zeta 1.35 (chosen, final design)', ...
            'step 4, ifac 0.05', 'step 4, ifac 0.20', 'step 4, ifac 0.30'});
pp_tests_c = struct('id', {}, 'wn', {}, 'zeta', {}, 'ifac', {}, 'p_obs', {}, 'desc', {});   % filled in 1C
fprintf('Tests: %s\n', strjoin({pp_tests.id}, ' '));

%% 2. Choose the test (the only line to change), design it and set the label
pp_id = ['T16'];

pp_all = [pp_tests, pp_tests_c];         % real poles and complex pair
pp_cur = pp_all(strcmp({pp_all.id}, pp_id));
assert(numel(pp_cur) == 1, 'Test %s is not (or twice) in pp_tests / pp_tests_c.', pp_id);
% pp_des is read by pole_place.m: its fields replace the Settings of pole_place.
% NaN of the test -> values of pp_fix; wn NaN -> re-solved for the wc of step 2
[pp_des, pp_u] = pp_test_design(pp_cur, pp_fix);
pp_used.(pp_cur.id) = pp_u;
pole_place                                % write down the table: PM, Ms, wc, chatter, poles

ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
run_label = pp_cur.id;                    % file name and key of T (T.T00, T.T01, ...)
fprintf('\n>> %s: %s (wn %g, zeta %g, ifac %g, p_obs %g). Next: build.\n', ...
        pp_cur.id, pp_cur.desc, pp_u.wn, pp_u.zeta, pp_u.ifac, pp_u.p_obs);
%% ROBOT
% 3. ROBOT: build (after every section 2)
qc_build_model(pp_mdl)

% 4. ROBOT: robot at home -> connect, then start
qc_connect_model(pp_mdl)

% 4a. 
qc_start_model(pp_mdl)

%% 5. Save the run (simulation: run_and_save runs the model first; robot: after the stop, ~50 s)
T.(matlab.lang.makeValidName(run_label)) = run_and_save(pp_mdl);
disp(T)

%% S. SIMULATION ONLY: every real-pole test of section 1, one after the other (~15 s each)
% Same switches as the robot runs: ff_on 1, fc_on 1, lead T_ff 4.5 ms, no disturbance.
% Run 1b before: REMOVE FF as on the robot.
assert(strcmp(pp_mode, 'sim'), 'Section S is for pp_mode = ''sim''.');
for pp_k = 1:numel(pp_tests)
    pp_cur = pp_tests(pp_k);
    [pp_des, pp_u] = pp_test_design(pp_cur, pp_fix);     % explicit values: no re-solve
    pp_used.(pp_cur.id) = pp_u;
    pole_place                            % clears everything but T, fl, pp_* ...
    ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
    run_label = pp_cur.id;
    T.(run_label) = run_and_save(pp_mdl);    % simulates and saves in data/sim
end
disp(T)

%% 1C. COMPLEX PAIR (simulation only): run after section S
% zeta < 1: the two poles of the pair are complex, -zeta*wn +- j*wn*sqrt(1 - zeta^2).
% wn = NaN: re-solved (pp_test_design) so that the crossover is the one of step 2 (pp_fix.wn
% 28 with zeta0 1.5, ifac0 0.25, wc ~ 38 rad/s): only the shape of the poles changes.
%   K01-K04  zeta 0.9 / 0.8 / 0.7 / 0.6 with ifac 0.25 (continuation of step 3, slow integral)
%   K05-K06  "PID shape": complex pair + FAST integral pole (ifac > 1, lambda > zeta*wn),
%            as the closed-loop poles of the best PID (pair zeta 0.82 + real pole -35.5)
pp_tests_c = struct( ...
  'id',    {'K01', 'K02', 'K03', 'K04', 'K05', 'K06'}, ...
  'wn',    {NaN  , NaN  , NaN  , NaN  , NaN  , NaN  }, ...
  'zeta',  {0.9  , 0.8  , 0.7  , 0.6  , 0.8  , 0.7  }, ...
  'ifac',  {0.25 , 0.25 , 0.25 , 0.25 , 2.0  , 1.0  }, ...
  'p_obs', {220  , 220  , 220  , 220  , 220  , 220  }, ...
  'desc',  {'complex pair zeta 0.9, ifac 0.25', 'complex pair zeta 0.8, ifac 0.25', ...
            'complex pair zeta 0.7, ifac 0.25', 'complex pair zeta 0.6, ifac 0.25', ...
            'PID shape: zeta 0.8, fast integral ifac 2.0', 'PID shape: zeta 0.7, integral ifac 1.0'});
fprintf('Complex tests: %s\n', strjoin({pp_tests_c.id}, ' '));

%% SC. SIMULATION ONLY: every complex test of 1C (same switches as section S)
assert(strcmp(pp_mode, 'sim'), 'Section SC is for pp_mode = ''sim''.');
for pp_k = 1:numel(pp_tests_c)
    pp_cur = pp_tests_c(pp_k);
    try
        [pp_des, pp_u] = pp_test_design(pp_cur, pp_fix);   % wn re-solved for the same wc
    catch pp_err
        fprintf('%s skipped: %s\n', pp_cur.id, pp_err.message);  continue
    end
    pp_used.(pp_cur.id) = pp_u;
    pole_place
    ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
    run_label = pp_cur.id;
    T.(run_label) = run_and_save(pp_mdl);
end
disp(T)

%% 6a. KPIs of every step, model and robot, saved on disk (Errors, Margins, table, ranking)
% For every step and source: utils/pp_analyze_step.m -> data/<sim|lab>/pole_placement/
% analysis_runs_stats_<date>_<time>/ (Errors.png, Margins.png, analysis.txt with the table,
% the contour RMS per speed level and the ranking). Step 1 also saves Voltages_zoom.png
% (ringing of the observer, runs T03 T07 T05). One step takes ~1 min per source.
pp_all   = [pp_tests, pp_tests_c];
pp_traj  = genera_traiettoria('prova_finale', 'verifica', false);
pp_steps = { ...  % name        runs                                          x axis   sources
    'step1_obs',  {'T01','T02','T03','T04','T06','T07','T05'},                'pobs',  {'sim','lab'}
    'step2_wn',   {'T08','T09','T10','T11','T12'},                            'wn',    {'sim','lab'}
    'step3_zeta', {'T13','T14','T10','T16'},                                  'zeta',  {'sim','lab'}
    'step4_ifac', {'T18','T19','T10','T20'},                                  'ifac',  {'sim','lab'}
    'complex',    {'T16','K01','K02','K03','K04','K05','K06'},                'design',{'sim'}
    'obs_zoom',   {'T05','T07','T03'},                                        'pobs',  {'lab'} };
pp_out = {};
for pp_k = 1:size(pp_steps, 1)
    for pp_s = 1:numel(pp_steps{pp_k, 4})
        pp_zoom = [];
        if strcmp(pp_steps{pp_k, 1}, 'obs_zoom'), pp_zoom = 'auto'; end
        try
            pp_o = pp_analyze_step(pp_all, pp_steps{pp_k, 2}, pp_steps{pp_k, 3}, ...
                                   pp_steps{pp_k, 4}{pp_s}, pp_traj, pp_zoom);
            pp_out(end+1, :) = {pp_steps{pp_k, 1}, pp_steps{pp_k, 4}{pp_s}, pp_o}; %#ok<SAGROW>
        catch pp_err
            fprintf('%s (%s) not done: %s\n', pp_steps{pp_k, 1}, pp_steps{pp_k, 4}{pp_s}, pp_err.message);
        end
    end
end
disp(pp_out)                              % step, source, folder of the saved results

%% 6b. Best design only: error against the speed, for every shape, robot against model
% Newest T16 run of the robot (data/lab) and of the model (data/sim): contour RMS and max of
% every lap (5 speeds per shape). Saved in data/lab/analysis/speed_growth_T16/.
pp_f = {};
for pp_s = {'lab', 'sim'}
    if strcmp(pp_s{1}, 'lab'), pp_m = 'CNC_pp_obs'; else, pp_m = 'Model_pp_obs'; end
    pp_d = [dir(fullfile(root, 'data', pp_s{1}, 'pole_placement', [pp_m '_T16_*.mat'])); ...
            dir(fullfile(root, 'data', pp_s{1}, [pp_m '_T16_*.mat']))];
    assert(~isempty(pp_d), 'No T16 run in data/%s.', pp_s{1});
    [~, pp_j] = max([pp_d.datenum]);
    pp_f{end+1} = fullfile(pp_d(pp_j).folder, pp_d(pp_j).name); %#ok<SAGROW>
end
addpath(fullfile(root, 'scripts', 'plot'));
plot_speed_growth(pp_f, {'robot', 'model'}, 'T16');

%% 7. Disturbance: still trajectory (10 s) with a 0.5 V step at t = 5 s, then sections 3-5
traj = genera_traiettoria('fermo', 'durata', 10);  traj_ref = traj.dati;
set_param(pp_mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0.5; d_amp_3166 = 0.5;
run_label = 'dist_pp';

%% 8. Back to the final trajectory (rebuild after it)
traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
set_param(pp_mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0; d_amp_3166 = 0;