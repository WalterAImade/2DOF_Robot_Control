# PID + feedforward

One PID per motor on the joint angle, plus a feedforward from the reference trajectory. Same code for
simulation (`Model_pid_ff.slx`) and robot (`CNC_pid_ff.slx`). Back to the
[scripts README](../../README.md).

- **PID** `C(s) = Kp + Ki/s + Kd*N*s/(s + N)`, designed in frequency on the identified model.
- **Feedforward** (`ff_on`): voltage that the identified model needs to follow the reference speed and
  acceleration. It reads the reference `T_ff` = 4.5 ms ahead, to make up for the loop delay.
- **Friction compensator** (`fc_on`): `Vc_ff*tanh(w_ref/w_eps) - bv*w_ref`. It adds the Coulomb
  friction and removes the viscous part already contained in the feedforward.

`T_ff` and the friction parameters are in `parameters.m` (sections 5 and 7), shared by all the
controllers.

## Files

| file | what it does |
|---|---|
| `pid_tune.m` | **the design**: from `wc`, `pm`, `n_N`, `n_I` to the gains `kp/ki/kd_xxxx` and `N_pid` in the workspace, with a table of the margins |
| `pid_robot_tests.m` | **test session on the robot**, one section at a time: design, switches, build, start, save, comparison |

## Design (`pid_tune.m`)

| parameter | meaning |
|---|---|
| `wc` | crossover [rad/s], at most 51 rad/s: above it the model was not identified |
| `pm` | phase margin [deg], loop delay included |
| `n_N` | derivative filter, `N = n_N*wc` |
| `n_I` | integral action, `Ki/Kp = wc/n_I` |

`N` and `Ki/Kp` are fixed by these ratios; `Kp` and `Kd` are then solved exactly from the two
conditions at the crossover: `|L(j wc)| = 1` and phase `-180° + pm`. The table shows PM, GM, Ms, the
voltage noise for one encoder count, and the PM on the simulated plant.

Limits used in the tests: PM on the plant ≥ 45°, Ms ≤ 1.6, noise ≤ 0.2-0.3 V/count.

> [!NOTE]
> `pid_tune.m` is saved with `wc = 30`. The runs with feedforward of 14 Dec 2026 use `wc = 40`: set it
> before repeating them.

## Usage

```matlab
run scripts/setup                  % runs pid_tune too; answer s (simulation) or c (robot)
pid_tune                           % again after every change of the parameters
ff_on = 1;  fc_on = 0;             % feedforward / friction compensator
run_and_save('Model_pid_ff')       % simulates and saves in data/sim
```

On the robot use `pid_robot_tests.m`: build again after every change of gains or switches.
The saved runs are in [`data/lab/pid/`](../../../data/README.md).
