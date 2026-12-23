# Model identification and kinematics

How the motor model and the geometry used by every controller were obtained. Run these scripts
**from this folder**; the results are written by hand in `scripts/parameters.m`.
Back to the [scripts README](../README.md).

| step | script | result |
|---|---|---|
| 1. Motor model | `actuator_model.m` | $`G(s)=k/(s(\tau s+1))`$: the electrical pole is negligible |
| 2. Identification | `multisine_design.m` → `identification.m` | `k`, `tau` per motor (grey-box fit on a periodic multisine); the `*_load` ones (linkage attached) are used for control |
| 3. Kinematics | `kinematics.m` (writes `FK_classic.m`, `J_classic.m`) | closed-form forward kinematics and Jacobian of the four-bar linkage; inverse kinematics solved numerically |
| 4. Singularities | `singularities_check.m` | serial / parallel / degenerate singularities; safe square around home $`|q| \le 24.4°`$ (parallel singularity) |
| 5. Friction | `fit_friction.m` | motor model with separated Coulomb friction (`*_fric` in `parameters.m`, section 5), with the input delay fixed at 3.5 ms |

The controllers are designed on the linear model of step 2. The results of step 5 are used for:

- the **friction compensator** of the controllers (`Vc_xxxx_ff`, `bv_xxxx`, section 7);
- the **simulated plant** (`*_plant`, section 6): `k` and `tau` of step 5 plus the delay, as a
  realistic model error. Its Coulomb friction is off (`Vc = 0`): the compensator is evaluated on
  the robot only.
