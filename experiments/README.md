# Navigation experiments

This directory holds the configuration files and scripts used for the final domestic navigation evaluation.

## Configurations

| ID | Global planner | Local controller | Velocity | Nav2 configuration |
| --- | --- | --- | --- | --- |
| DMP | NavFn Dijkstra | MPPI | Fixed | `configs/navfn_dijkstra.yaml` |
| AMP | NavFn A* | MPPI | Fixed | `configs/navfn_astar.yaml` |
| AMA | NavFn A* | MPPI | Adaptive | `configs/navfn_astar_adaptive.yaml` |
| ADW | NavFn A* | DWB | Fixed | `configs/dwb.yaml` |
| ADW_T1 | NavFn A* | DWB | Fixed | `configs/dwb_sim_time_1_0.yaml` |
| ADW_T2 | NavFn A* | DWB | Fixed | `configs/dwb_sim_time_2_0.yaml` |

The last two configurations are DWB prediction-horizon sensitivity variants (1.0 and 2.0 s, vs 1.5 s in ADW), tested in S2 only. AMA runs the adaptive velocity node alongside its Nav2 configuration. These are full parameter files, not partial parameter patches.

## Experiment record

- `configs/domestic_scenarios.yaml`: fixed map, start and goal poses for S1 open room, S2 doorway and S3 multi-room.
- `experiment_matrix.csv`: 42 recorded formal trials, including configuration, scenario, run ID, outcome and map poses.
- `checkConfigs.py`: checks the six Nav2 configs, sensor topics, scenario values and matrix structure without starting ROS 2.
- `analysis/analyseTrials.py`: audits raw trial outputs and builds CSV summaries.
- `analysis/analyseTrialsV2.py`: generates the final set of plots from `master_results.csv`.

The formal matrix includes 36 primary trials (four configurations × three scenarios × three repetitions) and six DWB sensitivity trials. The recorded result is 41 successes and one aborted run (`ADW_S3_R02`). The successful replacement for the second T2 repetition is `ADW_T2_S2_R02_RETRY01`; its `formal_id` remains `ADW_T2_S2_R02`.

Historical development/validation attempts are not counted in the 42 formal trials.

## Running a trial

Start the simulation, LiDAR processing, localisation and one Nav2 configuration as described in the repository's top-level README. From a sourced Ubuntu/ROS 2 terminal in the workspace root:

```bash
python3 experiments/checkConfigs.py
bash scripts/startNavigation.sh AMP
```

With navigation active, in another terminal:

```bash
python3 -u scripts/runWheelchairTrial.py --workspace "$PWD" --trial-id VERIFY_AMP_S1_001 --scenario S1_open_room --config-label AMP --dry-run
```

Remove `--dry-run` only after checking the simulator state, start/goal poses and the active Nav2 configuration. The trial runner verifies the active planner/controller settings, resets the wheelchair, collects safety data, executes the goal and saves trial outputs. It will refuse a reused trial ID; do not overwrite formal trial records.

Results are written under `results/trial_runs/<trial_id>/` and `results/navigation_trials.csv` in the workspace. These folders are not included in the source-only handover archive; retain the raw results separately.

To regenerate results tables and plots when the raw trial data is present:

```bash
python3 experiments/analysis/analyseTrials.py --workspace "$PWD"
python3 experiments/analysis/analyseTrialsV2.py
```

Review `results/analysis/data_audit.csv` and `audit_report.md` before using the generated summaries. Aborted trials have partial measurements; their time and distance should not be treated as successful completion metrics. The safety score is a heuristic measure, not a validated collision-risk estimate.

## Requirements and limits

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox and the project's controller/sensor dependencies are expected. Use a **fixed map with localisation** for comparable formal runs. Only one Nav2 configuration should be running at a time; restart Nav2 when switching global or local controllers.

The cleaned workspace has also been checked manually on Ubuntu: Gazebo and LiDAR processing ran, and a Nav2 goal succeeded. The full automated trial runner and results-regeneration workflow still require verification.