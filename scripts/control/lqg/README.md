# LQG: Kalman filter + LQR + feedforward

Back to the [scripts README](../../README.md).

One controller per motor (3165, 3166), robot model `slx/CNC_LQG.slx`, simulation model
`slx/Model_LQG.slx`:

- **Kalman filter** (continuous, `lqe`) on the augmented state `[theta, omega, d]`, where `d` is an
  input disturbance in volts (friction, load, model errors). `Q_omega` and `Q_d` maximize the
  innovation log-likelihood on bench data; `R` comes from the encoder quantization,
  `(2*pi/4096)^2/12`, multiplied by `fattore_Rn` for the filter used in the loop (slower observer,
  quieter voltage).
- **LQR** with Bryson weights `theta_max_lqr`, `omega_max_lqr`, `u_max_lqr`:
  `u = -K*[theta_hat - theta_ref; omega_hat - omega_ref] - d_hat - u_ff`.
- **Feedforward** `u_ff = (omega_ref + tau*alpha_ref)/k` from the inverse kinematics.

Model coordinates: `theta_model = -theta_encoder` (a positive voltage gives a negative encoder angle).
The trajectory comes from a From Workspace block (`Data = traj_ref = [t x y vx vy ax ay]`),
written by `setup.m` with `genera_traiettoria` (`scripts/trajectory/`).

## Files

| file | what it does |
|---|---|
| `lqg_robot_tests.m` | **test session** (robot or simulation), one section at a time: goes through the test plan by itself |
| `piano/` | `lqg_piano` (table of the configurations A1-E5), `lqg_genera_config` (writes `data/lqg/config/kf_<ID>.mat`) |
| `sessione/` | `lqg_coda` (ordered list of the tests), `lqg_carica` (loads a configuration), `lqg_salva` (saves the run in `data/lqg/prove/LAB` or `SIM`), `lqg_mostra` (quick figure and indices) |
| `kalman/datiKFProcessing.m` | Kalman (Q by log-likelihood, R, `fattore_Rn`) + LQR (Bryson) for both motors -> `data/lqg/kf_lab.mat` |
| `kalman/KF.m` | log-likelihood scan of Q, called by `datiKFProcessing.m` |
| `kalman/salva_dati_kf.m` | after a run with the trajectory `raccolta_dati` ("Data Identification" blocks active): `data/lqg/dati_lab_XXXX.mat` |
| `lqg_root.m` | root of the repository (paths) |
| `analysis/analizza_prova.m` | all the LQG plots of one run: XY, tracking/contour error, observer, voltage split (LQR theta / omega / d / ff), noise spectrum, indices per lap |
| `analysis/leggi_segnale.m` | reads a To Workspace signal in any format |

## Test plan

One parameter per series (`piano/lqg_piano.m`), around the baseline A4:

| series | what changes |
|---|---|
| A | `theta_max` of the LQR, with the observer slowed down or sped up along with it |
| B | `omega_max` of the LQR |
| C | `theta_max` of the LQR, same observer |
| D | `fattore_Rn`: speed of the observer |
| E | pole of the disturbance estimate; also run with a 0.5 V step (`_dist`) |

## Data

In `data/lqg/`, committed ([data README](../../../data/README.md)):

- `kf_lab.mat`: filters and gains in use (R x20 / x10, `theta_max` 10 deg), read by `setup.m`;
- `dati_lab_3165.mat`, `dati_lab_3166.mat`: bench data of the Kalman filter, read by `datiKFProcessing`.

Written there by the scripts, not committed: `stime_kf_motoreXXXX.mat` (estimates on the bench data),
`config/` (gains of the test plan), `prove/LAB` and `prove/SIM` (runs saved by `lqg_salva`). The robot
runs of 14 Dec 2026 are in `data/lab/lqg/`.

## Workflow

```matlab
% test plan A-E (sim or robot): lqg_robot_tests.m, one section at a time
% comparison with the other controllers in simulation: see the main README (setup + start)

% one LQG run with its own analysis (from the repository root)
%   scripts/setup.m: setup_cfg.controllers = {'LQG'}, setup_cfg.trajectory = '...'
run scripts/setup                      % -> Build, Connect, Run of CNC_LQG.slx
analizza_prova                         % analysis of the run still in the workspace
f = salvaprove('CNC_LQG', 'nota');     % saves it: data/lab/CNC_LQG_<date>_<time>_..._nota.mat
analizza_prova(f)                      % later, from the file

% new Kalman filter (only when needed)
%   scripts/setup.m: setup_cfg.trajectory = 'raccolta_dati', setup_cfg.controllers = {'LQG'},
%   "Data Identification" blocks active, run on the robot, then:
salva_dati_kf          % data/lqg/dati_lab_3165.mat, dati_lab_3166.mat
datiKFProcessing       % data/lqg/kf_lab.mat  -> run scripts/setup again
```
