# Data

Saved experiments. Back to the [main README](../README.md).

| folder | content | in git |
|---|---|:---:|
| `id/` | multisine experiments for the motor identification | yes |
| `lab/` | runs on the robot, one folder per controller | yes |
| `lqg/` | Kalman filter, LQR gains and LQG runs ([LQG README](../scripts/control/lqg/README.md)) | no |
| `sim/` | simulation runs | no |

`setup.m` needs `lqg/kf_lab.mat`. The `lqg/` folder can be restored from the git history (version of
8 Dec 2026):

```
git restore --source=9ae3612 data/lqg
```

## Identification (`id/`)

`data_<motor>_seed<n>[_load].mat`: motor 3165 or 3166; seed 30 = estimation, 29 = validation;
`_load` = linkage attached. Variable `data`, rows `[time; voltage; angle in degrees]`.
`multisine_design.mat` is the input signal (`scripts/model_id/multisine_design.m`).

## Robot runs (`lab/`)

What each file contains and how to plot it: [plot README](../scripts/plot/README.md). Path of the
labelled runs: `prova_finale`, except the disturbance tests (`dist`: robot still, 0.5 V step).

| folder | file name | meaning of the label |
|---|---|---|
| `pid/` | `CNC_pid_ff_<label>_<date>_<time>_7.mat` | `wc`: crossover; `pm`: phase margin; `N`: `n_N`; `FF`: feedforward; `fc`: friction compensator; `noLead`: `T_ff = 0` |
| `pole_placement/` | `CNC_pp_obs_<test>_<date>_<time>.mat` | `T00`-`T20`: tests listed in `pp_robot_tests.m`; `runs_stats_*.txt`: indices written by `plot_runs` |
| `lqg/` | `LAB_<configuration>[_FF or _noFF].mat` | `A1`-`E5`: configurations of `lqg_piano.m`; `Tff0`: feedforward without lead; `sessione_*.txt`: log of the session |
| `mpc/` | `CNC_MPC_<label>_<date>_<time>_7.mat` | setting changed from the baseline B0 (`r300`: `w.r = 300`, `sd0p1`: `kf.sig_d = 0.1`, ...) |

> [!WARNING]
> Some labels in `pid/` do not match the gains saved in the file. The gains are the ones really used:
>
> | file | label | real design |
> |---|---|---|
> | `CNC_pid_ff_wc20_FF_20261130_165340_7` | `wc20_FF` | `wc` 40 |
> | `CNC_pid_ff_wc20_FF_20261214_144956_7` | `wc20_FF` | `wc` 40 |
> | `CNC_pid_ff_wc20_FF_fc_20261214_145917_7` | `wc20_FF_fc` | `wc` 40 |
> | `CNC_pid_ff_pm45_20261130_161218_7` | `pm45` | `wc` 50, `pm` 60 |
> | `CNC_pid_ff_pm45_20261130_162247_7` | `pm45` | `wc` 40, `pm` 75 |
> | `CNC_pid_ff_wc20_20261130_155513_7` | `wc20` | not a design of `pid_tune.m` with `n_I` = 5: do not compare it with the others |
