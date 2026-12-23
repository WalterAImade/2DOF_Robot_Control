%% DELAY_ESTIMATE - input delay Td of the loop, motors with the linkage
% procest with the P1ID structure (integrator, one pole, delay), fit restricted to the excited
% band by a weighting filter. The input is held by a ZOH: Td does not include the hold.
% Value used: Td_fric in parameters.m (3.5 ms).
clear; clc;
here     = fileparts(mfilename('fullpath'));
data_dir = fullfile(here, '..', '..', 'data', 'id');
opt = procestOptions('InitialCondition', 'zero', 'WeightingFilter', [4 60]);   % [rad/s]

fprintf('%-6s %-5s %9s %10s\n', 'motor', 'seed', 'Td [ms]', 'tau [ms]');
for motor = {'3165', '3166'}
    for seed = {'30', '29'}                   % 30 = estimation, 29 = validation
        d = load(fullfile(data_dir, ['data_' motor{1} '_seed' seed{1} '_load.mat'])).data;
        if size(d, 1) == 3, d = d.'; end      % [t, u, y]
        z = iddata(-d(:, 3), d(:, 2), mean(diff(d(:, 1))));   % minus: encoder direction
        s = procest(z, 'P1ID', opt);
        fprintf('%-6s %-5s %9.2f %10.1f\n', motor{1}, seed{1}, 1e3*s.Td, 1e3*s.Tp1);
    end
end
