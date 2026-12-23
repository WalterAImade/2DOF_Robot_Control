# Pole placement + Luenberger observer

State feedback on angle and speed with an integral state, gains by pole placement on the
identified motor model; the speed comes from a Luenberger observer. Same code for simulation
(`Model_pp_obs.slx`) and robot (`CNC_pp_obs.slx`). Back to the [scripts README](../../README.md).

## Files

| file | what it does |
|---|---|
| `pole_place.m` | **the design**: from `wn`, `zeta`, `ifac` and the observer poles to the gains in the workspace, with the requirement table. The function that computes the gains (`pp_core`) is at the end of the file |
| `pp_robot_tests.m` | **test session**, simulation or robot, one section at a time: list of tests, design, build / connect / start, save, analysis of every step |
| `pp_tune_analyze.m` | analysis of saved runs: table, figures (errors, margins) and ranking. Called by section 6a of `pp_robot_tests.m` for every step |

Used from [`../../plot`](../../plot): `plot_runs.m` (errors per speed level and per shape,
margins of the saved runs, writes the `runs_stats_*.txt` report that `pp_tune_analyze.m` reads).

## Theory in short

- Motor model (encoder degrees): `theta' = omega`, `omega' = -omega/tau + (b/tau) u`, with an
  integral state `eI' = r - theta`.
- Controller poles: the pair `s^2 + 2 zeta wn s + wn^2` (complex if `zeta < 1`, two real poles
  if `zeta > 1`) and the integral pole `-lambda`, `lambda = ifac*zeta*wn`. The gains come from
  Ackermann's formula.
- Observer poles `p_obs` (rad/s), also by Ackermann, on the dual system.
- Separation principle: the closed loop has 5 poles = 3 controller poles + 2 observer poles.

## Parameters and requirements

- `wn`, `zeta`: speed and damping of the pair; `ifac`: integral pole `lambda = ifac*zeta*wn`;
  `p_obs`: observer poles [rad/s].
- The requirements are only checked (table of `pole_place.m`, `*` = not met): peak voltage
  on a 3 deg step <= 4.8 V, phase margin >= 60 deg, Ms <= 1.6, chatter <= 0.25 V,
  slowest pole >= 10 rad/s, crossover wc <= 40 rad/s, gain margin >= 6 dB (loop with the
  delay `Td = Ts/2 + 3.5 ms`).

## How to use

- **One design**: write the values in the Settings of `pole_place.m` (`mode = 'params'`, or
  `'poles'` for the 3 poles of each motor) and run it: the table and the Simulink variables
  are written.
- **Test session**: `pp_robot_tests.m`, one section at a time.
  Simulation: sections 0, 1, then S (tests T) and SC (complex pair K), then 6a and 6b.
  Robot: `pp_mode = 'robot'`, sections 0, 1, then for every test 2, 3, 4, 4a, 5.
  The runs are saved in `data/sim` or `data/lab`; the analysis of every step in
  `data/<sim|lab>/pole_placement/analysis_runs_stats_<date>_<time>/`.

## Tuning in sequence (`pp_robot_tests.m`)

One parameter per step, the ones chosen before stay fixed:
observer -> `wn` (fixes the crossover wc) -> `zeta` -> `ifac`.

The loop gain near wc depends on `wn`, `zeta` and `ifac` together, so changing only `zeta` or
`ifac` would also move wc, and the effect of the parameter could not be told from the effect
of a different bandwidth. For this reason, in steps 3 and 4 (and in the complex pair, K01-K06)
`wn` is recomputed so that wc stays the one of step 2; then phase margin, Ms and the errors
change only because of the parameter of the step. The recomputed values are written as fixed
numbers in the test list (section 1 of `pp_robot_tests.m`).

How to recompute `wn` for a new `zeta` or `ifac` (same wc as the previous step):
1. Write the new `zeta` (or `ifac`) in `pole_place.m`, keep the old `wn`, run it, read wc in
   the table (worst motor).
2. `wn_new = wn_old * wc_target / wc_read`, where `wc_target` is the wc of the step to keep.
3. Run again with `wn_new` and repeat 2 once or twice: wc grows almost like `wn` (a bit faster),
   so the rule converges in about 3 runs, to about 0.02 rad/s in `wn`.
