# Data

Saved experiments. Back to the [main README](../README.md).

| folder | content | in git |
|---|---|:---:|
| `id/` | multisine experiments for the motor identification | yes |
| `lab/` | runs on the robot, one folder per controller | yes |
| `lqg/` | Kalman filter: gains in use and bench data ([LQG README](../scripts/control/lqg/README.md#data)) | yes |
| `sim/` | simulation runs | no |

## Identification (`id/`)

`data_<motor>_seed<n>[_load].mat`: motor 3165 or 3166; seed 30 = estimation, 29 = validation;
`_load` = linkage attached. Variable `data`, rows `[time; voltage; angle in degrees]`.
`multisine_design.mat` is the input signal (`scripts/model_id/multisine_design.m`).

## Robot runs (`lab/`)

What each file contains and how to plot it: [plot README](../scripts/plot/README.md). Path of the
labelled runs: `prova_finale`, except the disturbance tests (`dist`: robot still, 0.5 V step).

| folder | file name | meaning of the label |
|---|---|---|
| `pid/` | `CNC_pid_ff_<label>_<date>_<time>_7.mat` | `wc`: crossover; `pm`: phase margin; `N`: `n_N`; `FF`: feedforward; `fc`: friction compensator; `lead` / `noLead`: feedforward read `T_ff` ahead or not |
| `pole_placement/` | `CNC_pp_obs_<test>_<date>_<time>.mat` | `T00`-`T20`: tests listed in `pp_robot_tests.m`; `runs_stats_*.txt`: indices written by `plot_runs` |
| `lqg/` | `LAB_<configuration>[_FF or _noFF].mat` | `A1`-`E5`: configurations of `lqg_piano.m`; `Tff0`: feedforward without lead; `sessione_*.txt`: log of the session |
| `mpc/` | `CNC_MPC_<label>_<date>_<time>_7.mat` | setting changed from the baseline B0 (`r300`: `w.r = 300`, `sd0p1`: `kf.sig_d = 0.1`, ...) |

> [!NOTE]
> - `CNC_pid_ff_old_gains_20261130_155513_7`: gains that `pid_tune.m` does not give (crossover about
>   80 rad/s, phase margin about 35°). Do not compare it with the others.
> - `CNC_pp_obs_T01_20261214_153017`: damaged file, it does not open. Use the other `T01` runs.
