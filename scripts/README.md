# Scripts

Run `setup` first (`run scripts/setup` from the repository root, or open it and press Run; every
`*_robot_tests.m` calls it in its section 0): it adds every folder below to the path.

| folder / file | what it holds |
|---|---|
| `setup.m` | session start: robot or simulation, designs, trajectory `traj_ref`, model check |
| `start.m` | **simulation only**: runs the three `Model_*.slx` in a row, saves and compares them |
| `parameters.m` | every constant: datasheet, identified motor models, simulated plant |
| [`model_id/`](model_id/README.md) | motor model, identification, kinematics, singularities, friction |
| [`trajectory/`](trajectory/README.md) | reference paths and their joint-limit check |
| `control/` | one folder per controller (table below) |
| `setup_tools/` | helpers of `setup.m` / `start.m` (design runner, model check, sequence) and the save of a run: `run_and_save.m`, `salvaprove.m` (in `data/sim` or `data/lab`), `run_and_save_deferred.m` (called by the model callbacks at the stop, never by hand) |
| [`plot/`](plot/README.md) | `plot_runs`, `validate_controllers`, `compare_controllers`, `plot_speed_growth`: errors, voltages, margins of saved runs, same figures for several controllers |

## Controllers

| controller | where | README |
|---|---|---|
| PID + feedforward | `control/pid/` | [README](control/pid/README.md) |
| Pole placement + observer | `control/pole_placement/` | [README](control/pole_placement/README.md) |
| LQG | `control/lqg/` | [README](control/lqg/README.md) |
| MPC | `control/mpc/` | [README](control/mpc/README.md) |

Same pattern for each: a design script writes the gains to the workspace, `Model_<name>.slx`
tests them in simulation, `CNC_<name>.slx` runs them on the robot, a `*_robot_tests.m` script
runs and saves the tests one at a time.
