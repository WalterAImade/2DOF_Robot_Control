# MPC on contour and lag error

One MPC for both motors: it weighs the error **normal** to the path (contour) more than the one
**along** it (lag), because only the first one changes the drawing. Simulation `Model_MPC.slx`, robot
`CNC_MPC.slx`. Back to the [scripts README](../../README.md).

## How it works

At every sample (2 ms):

1. `kalman_step` estimates the state and an input disturbance `d` [V] (friction, model errors).
2. `refWindow` takes the next `N` samples of the reference.
3. `mpc_step` solves a QP on the next voltages and applies only the first one:

   `min  sum( qc*e_contour^2 + ql*e_lag^2 ) + r*|du|^2`   with   `|u| <= 6 V`

4. `friction_ff` adds the friction compensator, if `fc_on = 1` (same law as the other controllers).

The errors are linearized around the reference with the Jacobian of the linkage. The input delay is
part of the prediction model: the state also holds the last `Nd` voltages.

## Files

| file | what it does |
|---|---|
| `prepare_mpc.m` | **the design**: reference, inverse kinematics, prediction matrices, Kalman gain. Leaves everything in the workspace and saves `data/mpc_<shape>.mat` |
| `mpc_robot_tests.m` | **test session on the robot**, one section at a time |
| `mpc_sim_check.m` | closed loop in plain MATLAB, without Simulink: errors, voltage, QP iterations and time |
| `mpc_step.m`, `kalman_step.m`, `refWindow.m`, `friction_ff.m` | code of the MATLAB Function blocks of the models (copied inside the `.slx`, not linked) |
| `generate_trajectory.m` | path from `genera_traiettoria` (e.g. `prova_finale`), or a simple triangle, square or circle, with tangent and normal |
| `sync_cnc_mpc.m` | one-time copy of the friction blocks from `Model_MPC` to `CNC_MPC` |

## Parameters (section 1 of `prepare_mpc.m`)

| parameter | baseline B0 | meaning |
|---|---|---|
| `N`, `Nu` | 50, 20 | prediction horizon (0.1 s) and control horizon [samples] |
| `w.qc`, `w.ql` | 1e8, 1e5 | weights of contour and lag error [1/m²] |
| `w.r` | 100 | weight of the voltage increments [1/V²] |
| `kf.sig_d` | 0.01 | how fast the disturbance estimate moves [V per sample] |
| `Nd` | 2 | input delay in the prediction model [samples] |

To try a value without editing the file, set `mpc_set` before the design, e.g.
`mpc_set = 'w.r = 300;'` (`''` = B0).

## Usage

`prepare_mpc.m` needs `FK_classic.m` and `J_classic.m`: run `model_id/kinematics.m` once, from its
folder (Symbolic Math Toolbox).

```matlab
run scripts/setup          % paths and parameters (it does not open the MPC models)
mpc_set = '';              % baseline
prepare_mpc                % design
mpc_sim_check              % quick check without Simulink
```

On the robot use `mpc_robot_tests.m`. The saved runs are in [`data/lab/mpc/`](../../../data/README.md).

> [!WARNING]
> Not everything here is aligned with `prepare_mpc.m` yet: `friction_ff.m` and the blocks
> `kalman_step` (4 states, no delay) and `friction_ff` inside `Model_MPC.slx` and `CNC_MPC.slx` are
> older versions, so the models and `mpc_sim_check.m` do not run with the current design. The aligned
> versions are in the `submit` branch.
