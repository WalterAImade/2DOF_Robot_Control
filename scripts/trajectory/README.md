# Trajectories

Reference paths for the pen and their check against the joint limits. Back to the
[scripts README](../README.md).

| file | what it does |
|---|---|
| `genera_traiettoria.m` | **all the paths**, computed in advance: `traj.dati = [t x y vx vy ax ay]` sampled at Ts = 2 ms and the table of the laps `traj.fasi`. Names: `prova_finale`, `quadrato`, `rombo`, `cerchio`, `saturazione_*`, `raccolta_dati`, `fermo` (`genera_traiettoria('elenco')`). The models read the table from the workspace variable `traj_ref` (`setup.m`, robot tests) |
| `prova_finale.m` | the final test seen as a function of time, `[x,y,vx,vy,ax,ay] = prova_finale(t)`, with the query of the laps for `t < 0`. It only reads `genera_traiettoria('prova_finale')`: the path is defined there, once |
| `check_trajectory.m` | joint angles, speeds, working region and feedforward voltage of `prova_finale`, then the Simulink model on that same path; run it before using a new path |

`genera_traiettoria` has its own check too (`verifica`). `model_id/singularities_check.m`
checks the singularities of any path of this folder.
