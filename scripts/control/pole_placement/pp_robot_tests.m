%% POLE PLACEMENT TESTS - simulation and robot (one section at a time, Ctrl+Enter)
% Tuning in sequence, one parameter per step (designs run on the robot on 14 Dec 2026):
%   step 1  T00-T07      observer poles p_obs   200 / 100 / 183 / 220 / 257 / 440 / 300 / 350
%   step 2  T08-T12      wn                     20 / 26 / 28 / 30 / 38
%   step 3  T13 T14 T16  zeta                   2.0 / 1.6 / 1.35   (+ T10 = 1.5)
%   step 4  T18-T20      ifac                   0.05 / 0.20 / 0.30 (+ T10 = 0.25, at zeta 1.5)
%   complex pair, simulation only:  K01-K06
% Once a parameter is chosen it stays fixed, and the other ones are RECOMPUTED so that the
% requirement fixed before does not change. Step 2 fixes wn and with it the crossover wc, the
% bandwidth of the loop (about 38.5 rad/s). The loop gain near wc depends on wn, zeta and ifac
% TOGETHER, so changing only zeta or ifac would also move wc, and a better or worse result
% could come from the different bandwidth instead of the parameter under test. So the wn of
% steps 3, 4 and of K01-K06 was solved (bisection) to keep the same wc: it is written below as
% a fixed value, and the table of pole_place.m prints wc to check it. Then phase margin, Ms and
% the errors change only because of the parameter of the step.
%
% SIMULATION: sections 0, 1, then S (T tests), SC (K tests), 6a (KPIs of every step), 6b.
% ROBOT: pp_mode = 'robot', sections 0, 1, then for every test 2, 3, 4, 4a, 5.
% REMOVE FF: in the robot runs of 14 Dec the sum "REMOVE FF" of the observer input of motor 3165
% was '+|-' (wrong: the friction compensation is counted twice instead of removed), 3166 was right.
% For model runs comparable with them, set the same sum in Model_pp_obs (motor 3165).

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
    % setup.m also prepares the LQG model and stops without data/lqg/kf_lab.mat: do only
    % what pole placement needs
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

%% 1. Test list (fixed values: the wn of steps 3, 4 and of the complex pair is already solved)
% wn [rad/s] speed of the pair      zeta [-] damping of the pair (> 1 real poles, < 1 complex pair)
% ifac [-] integral pole = ifac*zeta*wn      p_obs [rad/s] observer poles (both motors)
% Names start with pp_: pole_place.m clears every other variable.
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

% Complex pair (simulation only), poles -zeta*wn +- j*wn*sqrt(1 - zeta^2), p_obs 220, wn solved
% for the crossover wc of T10 (wn 28, zeta 1.5, ifac 0.25: wc = 38.6 rad/s)
%   K01-K04  zeta 0.9 / 0.8 / 0.7 / 0.6, slow integral pole (ifac 0.25)
%   K05-K06  "PID shape": fast integral pole (ifac > 1), like the closed-loop poles of the best PID
pp_tests_c = struct( ...
  'id',    {'K01' , 'K02' , 'K03' , 'K04' , 'K05' , 'K06' }, ...
  'wn',    {36.48 , 37.89 , 39.19 , 40.31 , 23.44 , 31.61 }, ...
  'zeta',  {0.9   , 0.8   , 0.7   , 0.6   , 0.8   , 0.7   }, ...
  'ifac',  {0.25  , 0.25  , 0.25  , 0.25  , 2.0   , 1.0   }, ...
  'p_obs', {220   , 220   , 220   , 220   , 220   , 220   }, ...
  'desc',  {'complex pair zeta 0.9, ifac 0.25', 'complex pair zeta 0.8, ifac 0.25', ...
            'complex pair zeta 0.7, ifac 0.25', 'complex pair zeta 0.6, ifac 0.25', ...
            'PID shape: zeta 0.8, fast integral ifac 2.0', 'PID shape: zeta 0.7, integral ifac 1.0'});

pp_all = [pp_tests, pp_tests_c];
fprintf('Tests: %s\n', strjoin({pp_all.id}, ' '));

%% 2. Choose the test (the only line to change), design it and set the label
pp_id  = 'T16';
pp_cur = pp_all(strcmp({pp_all.id}, pp_id));
assert(numel(pp_cur) == 1, 'Test %s is not in the list of section 1.', pp_id);
pole_place                                % designs pp_cur: gains and requirement table

ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
run_label = pp_cur.id;                    % file name and key of T (T.T00, T.T01, ...)
fprintf('\n>> %s: %s (wn %g, zeta %g, ifac %g, p_obs %g). Next: build.\n', ...
        pp_cur.id, pp_cur.desc, pp_cur.wn, pp_cur.zeta, pp_cur.ifac, pp_cur.p_obs);
%% ROBOT
% 3. ROBOT: build (after every section 2)
qc_build_model(pp_mdl)

% 4. ROBOT: robot at home -> connect, then start
qc_connect_model(pp_mdl)

% 4a. ROBOT: start the model
qc_start_model(pp_mdl)

%% 5. Save the run (simulation: run_and_save runs the model first; robot: after the stop, ~50 s)
T.(matlab.lang.makeValidName(run_label)) = run_and_save(pp_mdl);
disp(T)

%% S. SIMULATION ONLY: every T test of section 1, one after the other (~15 s each)
% Same switches as the robot runs: ff_on 1, fc_on 1, lead T_ff 4.5 ms, no disturbance.
assert(strcmp(pp_mode, 'sim'), 'Section S is for pp_mode = ''sim''.');
for pp_k = 1:numel(pp_tests)
    pp_cur = pp_tests(pp_k);
    pole_place                            % designs pp_cur (clears everything but T, fl, pp_* ...)
    ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
    run_label = pp_cur.id;
    T.(run_label) = run_and_save(pp_mdl);    % simulates and saves in data/sim
end
disp(T)

%% SC. SIMULATION ONLY: every K test of section 1 (complex pair), same switches as section S
assert(strcmp(pp_mode, 'sim'), 'Section SC is for pp_mode = ''sim''.');
for pp_k = 1:numel(pp_tests_c)
    pp_cur = pp_tests_c(pp_k);
    pole_place
    ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
    run_label = pp_cur.id;
    T.(run_label) = run_and_save(pp_mdl);
end
disp(T)

%% 6a. KPIs of every step, model and robot, saved on disk
% pp_tune_analyze.m (step mode) takes the newest run of every test of a step and saves, in
% data/<sim|lab>/pole_placement/analysis_runs_stats_<date>_<time>/: Errors.png, Margins.png and
% analysis.txt (table, contour RMS per speed level, ranking). 'obs_zoom' also saves
% Voltages_zoom.png (ringing of the observer). About 1 min per step and source.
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
            % settings of pp_tune_analyze.m: the tests and runs of the step, x axis, source
            % (it leaves the folder of the results in pp_out_dir)
            an_over = struct('step_tests', pp_all, 'step_ids', {pp_steps{pp_k, 2}}, ...
                             'x_param', pp_steps{pp_k, 3}, 'step_src', pp_steps{pp_k, 4}{pp_s}, ...
                             'step_traj', pp_traj, 'step_zoom', pp_zoom);
            pp_tune_analyze
            pp_out(end+1, :) = {pp_steps{pp_k, 1}, pp_steps{pp_k, 4}{pp_s}, pp_out_dir}; %#ok<SAGROW>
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