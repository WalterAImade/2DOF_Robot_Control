%% MPC RUN SHEET - one section per run (order of the run sheet, safest first)
% Use: run section 0 of mpc_robot_tests.m once, then for each run:
%   1. Ctrl+Enter on the run's section HERE (sets the run and runs prepare_mpc, like section 1)
%   2. mpc_robot_tests.m: section 3 (build) -> section 4 (connect, start) -> section 5 (save)
% Or copy the 4 setting lines of a run into section 1 of mpc_robot_tests.m.
% Every section sets ALL the switches, so nothing carries over from the previous run.

%% Run 1  - B0 (baseline)   -> check time_to_complete max: it decides run 12
mpc_set    = '';
run_label  = 'mpc_B0';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 2  - step 1: r = 300
mpc_set    = 'w.r = 300;';
run_label  = 'mpc_r300';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 3  - step 3: ql = 1e6
mpc_set    = 'w.ql = 1e6;';
run_label  = 'mpc_ql1e6';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 4  - step 3: ql = 1e7
mpc_set    = 'w.ql = 1e7;';
run_label  = 'mpc_ql1e7';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 5  - step 4: sigma_d = 0.001 (slow disturbance estimate)
mpc_set    = 'kf.sig_d = 0.001;';
run_label  = 'mpc_sd0p001';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 6  - step 5: no delay in the prediction model
mpc_set    = 'Nd = 0;';
run_label  = 'mpc_Nd0';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 7  - step 6: friction compensator on   -> watch the velocity reversals
mpc_set    = 'fc_on = 1;';
run_label  = 'mpc_fc1';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 8  - step 1: r = 1000   -> lag at the corners of the fast laps
mpc_set    = 'w.r = 1000;';
run_label  = 'mpc_r1000';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 9  - step 1: r = 30   -> CHATTER, especially at the stops
mpc_set    = 'w.r = 30;';
run_label  = 'mpc_r30';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 10 - step 4: sigma_d = 0.1   -> VOLTAGE NOISE: stop if u rings
mpc_set    = 'kf.sig_d = 0.1;';
run_label  = 'mpc_sd0p1';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 11 - step 2: N = 25   -> corners of the fast laps, 6 V
mpc_set    = 'N = 25;';
run_label  = 'mpc_N25';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 12 - step 2: N = 100, Nu = 40   -> ONLY if run 1 had time_to_complete < 0.5 ms
mpc_set    = 'N = 100; Nu = 40;';
run_label  = 'mpc_N100';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% Run 13 - step 7: disturbance 0.5 V on motor 3165 at 5 s, robot at rest (path fermo, 20 s)
% Add the changes of the FINAL design before 'shape...', e.g. 'w.ql = 1e7; fc_on = 1; shape = ''fermo'';'
mpc_set    = 'shape = ''fermo'';';
run_label  = 'dist_mpc';
fc_on      = 0;
d_amp_3165 = 0.5; d_amp_3166 = 0; d_time = 5;
mpc_prepare_run

%% After run 13: back to the benchmark path, no disturbance
mpc_set    = '';
run_label  = 'mpc_B0';
fc_on      = 0;
d_amp_3165 = 0; d_amp_3166 = 0; d_time = 5;
disp('Switches reset to B0 (run a section above before building again).')
