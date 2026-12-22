% 2DOF ROBOT CONTROL - simulation package (MATLAB R2024b)
% R. Serraino, G. Livi, E. Castelli, M. Giovanelli
%
% HOW TO RUN (simulation)
%   run scripts/setup       answer s: designs, trajectory, checks of the models
%   start                   runs Model_pid_ff, Model_pp_obs, Model_LQG and compares them
%
%   MPC, after setup:
%   prepare_mpc
%   run_and_save('Model_MPC')
%
% The results are saved in data/, created by setup.
%
% FOLDERS
%   models/                       Model_* = simulation, CNC_* = real robot (need QUARC)
%   scripts/parameters.m          datasheet values and identified models
%   scripts/model_id/             motor identification, friction, kinematics, singularities
%   scripts/trajectory/           reference paths
%   scripts/control/              pid, pole_placement, lqg, mpc: design and test scripts
%   scripts/plot/                 comparison of the saved runs
%   scripts/setup_tools/          functions used by setup and start
%
% NOTES
%   identification, fit_friction and datiKFProcessing need the experimental data, not included.
%   Toolboxes: Control System, Simscape Multibody; System Identification for identification.m.
