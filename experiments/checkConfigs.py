#!/usr/bin/env python3
import csv
from pathlib import Path

import yaml

root = Path(__file__).resolve().parent
configDir = root / 'configs'

configFiles = {
    'DMP': ('navfn_dijkstra.yaml', False, 'nav2_mppi_controller::MPPIController', None),
    'AMP': ('navfn_astar.yaml', True, 'nav2_mppi_controller::MPPIController', None),
    'AMA': ('navfn_astar_adaptive.yaml', True, 'nav2_mppi_controller::MPPIController', None),
    'ADW': ('dwb.yaml', True, 'dwb_core::DWBLocalPlanner', 1.5),
    'ADW_T1': ('dwb_sim_time_1_0.yaml', True, 'dwb_core::DWBLocalPlanner', 1.0),
    'ADW_T2': ('dwb_sim_time_2_0.yaml', True, 'dwb_core::DWBLocalPlanner', 2.0),
}

for label, (filename, astar, plugin, horizon) in configFiles.items():
    with (configDir / filename).open(encoding='utf-8') as file:
        config = yaml.safe_load(file)
    controller = config['controller_server']['ros__parameters']
    planner = config['planner_server']['ros__parameters']['GridBased']
    assert controller['FollowPath']['plugin'] == plugin, label
    assert planner['use_astar'] is astar, label
    if horizon is not None:
        assert controller['FollowPath']['sim_time'] == horizon, label
    if label == 'AMA':
        assert controller['speed_limit_topic'] == '/wheelchair/adaptive_speed_limit'
    for scope in ('local_costmap', 'global_costmap'):
        costmap = config[scope][scope]['ros__parameters']['obstacle_layer']
        assert costmap['scan_front']['topic'] == '/scan_filtered', (label, scope)
        assert costmap['scan_rear']['topic'] == '/scan_rear', (label, scope)
    collision = config['collision_monitor']['ros__parameters']
    assert collision['scan']['topic'].lstrip('/') == 'scan_filtered', label
    print(f'{label}: {filename} OK')

with (configDir / 'domestic_scenarios.yaml').open(encoding='utf-8') as file:
    scenarios = yaml.safe_load(file)
assert scenarios['map_id'] == 'domestic_benchmark_v1'
assert len(scenarios['scenarios']) == 3
for scenario in scenarios['scenarios'].values():
    for pose in ('start', 'goal'):
        assert all(isinstance(scenario[pose][key], (int, float)) for key in ('x', 'y', 'yaw'))

with (root / 'experiment_matrix.csv').open(newline='', encoding='utf-8') as file:
    rows = list(csv.DictReader(file))
assert len(rows) == 42
assert len({row['trial_id'] for row in rows}) == 42
assert len({row['formal_id'] for row in rows}) == 42
assert sum(row['status'] == 'SUCCEEDED' for row in rows) == 41
assert sum(row['status'] == 'ABORTED' for row in rows) == 1
assert {row['configuration_id'] for row in rows} == set(configFiles)
for row in rows:
    label = row['configuration_id']
    assert row['config_file'] == 'configs/' + configFiles[label][0], row['trial_id']
    assert row['scenario_id'] in scenarios['scenarios'], row['trial_id']
    assert row['success'] == ('1' if row['status'] == 'SUCCEEDED' else '0'), row['trial_id']
    assert row['map_id'] == scenarios['map_id'], row['trial_id']
    for pose in ('start', 'goal'):
        expected = scenarios['scenarios'][row['scenario_id']][pose]
        for key, suffix in (('x', 'x_m'), ('y', 'y_m'), ('yaw', 'yaw_deg')):
            assert float(row[f'{pose}_{suffix}']) == expected[key], row['trial_id']
    if row['trial_id'] != row['formal_id']:
        assert (row['formal_id'], row['trial_id']) == (
            'ADW_T2_S2_R02', 'ADW_T2_S2_R02_RETRY01'
        )

print(f'{len(rows)} recorded trials validated (41 succeeded, 1 aborted)')
print('Offline file checks only; Nav2 startup and trial execution must be tested in ROS 2.')
