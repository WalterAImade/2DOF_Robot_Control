%% MPC_PREPARE_RUN - design of one robot run (same lines as section 1 of mpc_robot_tests.m)
% Called by the sections of mpc_runs.m after they set mpc_set, run_label, fc_on, d_amp_*.
% Needs section 0 of mpc_robot_tests.m (root, mdl).
run(fullfile(root, 'scripts', 'control', 'mpc', 'prepare_mpc.m'))
load_system(mdl);                           % setup does not open CNC_MPC
set_param(mdl, 'StopTime', num2str(traj.t(end)));
set_param(mdl, 'ExtModeTrigDuration', num2str(ceil(traj.t(end)/0.002) + 1000));   % buffer = whole run
fprintf('Run %s: %s  (fc_on %d, d_amp_3165 %.2f V)\n', run_label, mpc_set, fc_on, d_amp_3165);
fprintf('Next: mpc_robot_tests.m section 3 (build) -> 4 (connect, start) -> 5 (save)\n');
