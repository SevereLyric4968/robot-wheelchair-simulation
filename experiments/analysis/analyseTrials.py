#!/usr/bin/env python3
import argparse
import csv
import json
import math
import re
from collections import Counter, defaultdict
from pathlib import Path
from statistics import mean, stdev

CONFIGS = ('DMP', 'AMP', 'ADW', 'AMA', 'ADW_T1', 'ADW_T2')
SCENARIOS = ('S1', 'S2', 'S3')
FIELDS = (
    'trialId', 'formalId', 'config', 'scenario', 'repetition', 'state',
    'success', 'timeSimS', 'timeSource', 'distanceM', 'positionErrorM',
    'headingErrorDeg', 'recoveries', 'safetyScore', 'minClearanceM',
    'meanClearanceM', 'safetySamples', 'safetyCoveragePct', 'speedMessages',
    'meanSpeedLimitMps', 'averageRtf', 'pathMessages', 'stationary', 'issues'
)
METRICS = (
    'timeSimS', 'distanceM', 'positionErrorM', 'headingErrorDeg',
    'recoveries', 'safetyScore', 'minClearanceM', 'meanClearanceM',
    'meanSpeedLimitMps', 'averageRtf'
)


def asNumber(value):
    if value is None or value == '':
        return None
    try:
        result = float(value)
        return result if math.isfinite(result) else None
    except (ValueError, TypeError):
        return None


def get(data, *keys):
    for key in keys:
        if not isinstance(data, dict):
            return None
        data = data.get(key)
    return data


def writeCsv(path, rows, fields):
    with path.open('w', newline='', encoding='utf-8') as file:
        writer = csv.DictWriter(file, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def loadNavigationCsv(path):
    rows = defaultdict(list)
    if not path.exists():
        return rows
    with path.open(newline='', encoding='utf-8') as file:
        for row in csv.DictReader(file):
            rows[row.get('trial_id', '')].append(row)
    return rows


def formalDesign():
    expected = {}
    for config in CONFIGS:
        scenarios = ('S2',) if config.startswith('ADW_T') else SCENARIOS
        for scenario in scenarios:
            for rep in range(1, 4):
                trialId = f'{config}_{scenario}_R{rep:02d}'
                expected[trialId] = (config, scenario, rep)
    assert len(expected) == 42
    return expected


def main():
    parser = argparse.ArgumentParser(description='Audit and analyse formal wheelchair navigation trials')
    parser.add_argument('--workspace', type=Path, default=Path.home() / 'ros2_ws')
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args()

    ws = args.workspace.expanduser().resolve()
    root = ws / 'results' / 'trial_runs'
    csvPath = ws / 'results' / 'navigation_trials.csv'
    output = (args.output or ws / 'results' / 'analysis').expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    if not root.is_dir():
        parser.error(f'Trial directory not found: {root}')

    expected = formalDesign()
    csvRows = loadNavigationCsv(csvPath)
    audit = []
    master = []
    missing = []
    extras = []

    # Do not touch raw trial files or overwrite an original result.
    for formalId, (config, scenario, rep) in expected.items():
        trialId = 'ADW_T2_S2_R02_RETRY01' if formalId == 'ADW_T2_S2_R02' else formalId
        folder = root / trialId
        summaryPath = folder / 'run_summary.json'
        if not summaryPath.exists():
            missing.append(formalId)
            audit.append({'trialId': formalId, 'severity': 'ERROR', 'issue': f'Missing summary ({trialId})'})
            continue
        try:
            data = json.loads(summaryPath.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError) as error:
            missing.append(formalId)
            audit.append({'trialId': formalId, 'severity': 'ERROR', 'issue': f'Unreadable summary: {error}'})
            continue
        issues = []
        def flag(severity, message):
            issues.append(message)
            audit.append({'trialId': trialId, 'severity': severity, 'issue': message})

        navigation = data.get('navigationMetrics') or {}
        fromCsv = csvRows.get(trialId, [])
        if len(fromCsv) != 1:
            flag('ERROR', f'Expected one CSV row, found {len(fromCsv)}')
        if not navigation and len(fromCsv) == 1:
            navigation = fromCsv[0]
            flag('WARNING', 'Navigation metrics missing from summary; used CSV row')
        if navigation and len(fromCsv) == 1 and navigation.get('status') != fromCsv[0].get('status'):
            flag('ERROR', 'CSV status differs from summary navigation status')

        state = data.get('state', 'UNKNOWN')
        status = navigation.get('status')
        if state not in ('SUCCEEDED', 'ABORTED', 'FAILED', 'CANCELED', 'CANCELLED', 'TIMEOUT'):
            flag('ERROR', f'Unverified navigation outcome: {state}')
        if state != status:
            flag('ERROR', f'Summary state ({state}) != navigation status ({status})')
        if data.get('trialId') != trialId:
            flag('ERROR', f'Summary trialId mismatch: {data.get("trialId")}')
        if data.get('configLabel') != config or not data.get('configVerified'):
            flag('ERROR', 'Configuration label or verification mismatch')
        if not str(data.get('scenarioId', '')).startswith(scenario):
            flag('ERROR', 'Scenario mismatch')
        if data.get('resetVerified') is not True:
            flag('ERROR', 'Reset was not verified')

        stationary = get(data, 'postNavigationStationary', 'verified')
        if stationary is not True:
            flag('ERROR', 'Post-navigation stationary not verified')

        timeSim = asNumber(navigation.get('elapsed_sim_s'))
        timeSource = 'navigation_csv'
        if timeSim is None:
            timeSim = asNumber(get(data, 'activeNavigationWindow', 'elapsedSimSeconds'))
            timeSource = 'runner_goal_window' if timeSim is not None else 'missing'
            flag('INFO' if timeSim is not None else 'WARNING',
                 'Missing CSV navigation time; ' + ('recovered from activeNavigationWindow' if timeSim is not None else 'no valid goal window'))
        safety = data.get('safetyRecording') or {}
        samples = asNumber(safety.get('validSamples'))
        if not samples or safety.get('recordingError'):
            flag('ERROR', f'Safety recording invalid: {safety.get("recordingError")}')
        duration = asNumber(get(data, 'activeNavigationWindow', 'elapsedSimSeconds'))
        validCoverage = asNumber(safety.get('validCoveredSimSeconds'))
        coverage = round(100 * validCoverage / duration, 2) if duration and validCoverage is not None else None
        if coverage is not None and coverage < 80:
            flag('WARNING', f'Safety time coverage under 80%: {coverage}%')

        speed = data.get('speedLimitRecording') or {}
        if config == 'AMA' and (speed.get('valid') is not True or not speed.get('validAbsoluteMessages')):
            flag('ERROR', 'Adaptive speed-limit recording unverified')
        paths = get(data, 'pathRecording', 'topics', '/plan', 'messages')
        if not paths:
            flag('WARNING', 'No /plan messages recorded')

        master.append({
            'trialId': trialId, 'formalId': formalId, 'config': config,
            'scenario': scenario, 'repetition': rep, 'state': state,
            'success': int(state == 'SUCCEEDED'), 'timeSimS': timeSim,
            'timeSource': timeSource, 'distanceM': asNumber(navigation.get('travel_distance_m')),
            'positionErrorM': asNumber(navigation.get('final_position_error_m')),
            'headingErrorDeg': asNumber(navigation.get('final_heading_error_deg')),
            'recoveries': asNumber(navigation.get('recoveries')),
            'safetyScore': asNumber(safety.get('meanSafetyScoreTimeWeighted')),
            'minClearanceM': asNumber(safety.get('minimumClearanceMeters')),
            'meanClearanceM': asNumber(safety.get('meanClearanceMetersTimeWeighted')),
            'safetySamples': samples, 'safetyCoveragePct': coverage,
            'speedMessages': asNumber(speed.get('validAbsoluteMessages')) if config == 'AMA' else None,
            'meanSpeedLimitMps': asNumber(speed.get('meanSpeedLimitMps')) if config == 'AMA' else None,
            'averageRtf': asNumber(data.get('averageRtf')),
            'pathMessages': asNumber(paths), 'stationary': stationary,
            'issues': '; '.join(issues)
        })

    # Keep the failed infrastructure run in the audit, not in the 42 formal rows.
    infraId = 'ADW_T2_S2_R02'
    infraPath = root / infraId / 'run_summary.json'
    if infraPath.exists():
        try:
            infra = json.loads(infraPath.read_text(encoding='utf-8'))
            audit.append({'trialId': infraId, 'severity': 'INFO',
                          'issue': f'Preserved excluded infrastructure attempt: {infra.get("state")}; replacement ADW_T2_S2_R02_RETRY01'})
        except (OSError, json.JSONDecodeError):
            audit.append({'trialId': infraId, 'severity': 'WARNING', 'issue': 'Infrastructure attempt summary unreadable'})
    else:
        audit.append({'trialId': infraId, 'severity': 'WARNING', 'issue': 'Original infrastructure attempt directory absent'})

    known = set(expected) | {'ADW_T2_S2_R02_RETRY01'}
    for folder in sorted(root.iterdir()):
        if folder.is_dir() and re.match(r'^(DMP|AMP|ADW|AMA)(?:_T[12])?_S[123]_R\d\d', folder.name) and folder.name not in known:
            extras.append(folder.name)
            audit.append({'trialId': folder.name, 'severity': 'INFO', 'issue': 'Additional directory excluded from formal results'})

    writeCsv(output / 'master_results.csv', master, FIELDS)
    writeCsv(output / 'data_audit.csv', audit, ('trialId', 'severity', 'issue'))

    groups = defaultdict(list)
    for row in master:
        groups[(row['config'], row['scenario'])].append(row)
        groups[(row['config'], 'ALL')].append(row)

    summary = []
    for (config, scenario), rows in sorted(groups.items()):
        item = {'config': config, 'scenario': scenario,
                'attempts': len(rows), 'successes': sum(row['success'] for row in rows),
                'successRatePct': round(100 * sum(row['success'] for row in rows) / len(rows), 1)}
        for metric in METRICS:
            # Never treat incomplete runs as zero; use observed values and count denominators.
            eligible = [row for row in rows if row['success']] if metric in ('timeSimS', 'distanceM', 'positionErrorM', 'headingErrorDeg') else rows
            values = [row[metric] for row in eligible if row[metric] is not None]
            item[metric + '_n'] = len(values)
            item[metric + '_mean'] = round(mean(values), 5) if values else None
            item[metric + '_sd'] = round(stdev(values), 5) if len(values) > 1 else None
        summary.append(item)

    summaryFields = ['config', 'scenario', 'attempts', 'successes', 'successRatePct']
    for metric in METRICS:
        summaryFields += [metric + '_n', metric + '_mean', metric + '_sd']
    writeCsv(output / 'summary_statistics.csv', summary, summaryFields)

    pairs = [('DMP', 'AMP', 'global_planner'), ('AMP', 'ADW', 'local_controller'),
             ('AMP', 'AMA', 'adaptive_velocity'),
             ('ADW_T1', 'ADW', 'dwb_horizon_1_vs_1_5'),
             ('ADW', 'ADW_T2', 'dwb_horizon_1_5_vs_2')]
    lookup = {(r['config'], r['scenario']): r for r in summary}
    comparisons = []
    for configA, configB, comparison in pairs:
        scenarios = ('S2',) if comparison.startswith('dwb_horizon') else SCENARIOS
        for scenario in scenarios:
            a, b = lookup.get((configA, scenario)), lookup.get((configB, scenario))
            if not a or not b:
                continue
            for metric in METRICS:
                vA, vB = a[metric + '_mean'], b[metric + '_mean']
                comparisons.append({'comparison': comparison, 'scenario': scenario,
                                    'configA': configA, 'configB': configB, 'metric': metric,
                                    'meanA': vA, 'meanB': vB,
                                    'differenceBMinusA': round(vB - vA, 5) if vA is not None and vB is not None else None,
                                    'nA': a[metric + '_n'], 'nB': b[metric + '_n']})
    writeCsv(output / 'comparisons.csv', comparisons,
             ('comparison', 'scenario', 'configA', 'configB', 'metric', 'meanA', 'meanB', 'differenceBMinusA', 'nA', 'nB'))

    # Optional charts; the CSVs and audit work with only Python's standard library.
    figures = output / 'figures'
    figures.mkdir(exist_ok=True)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        for metric, ylabel, filename in (
            ('timeSimS', 'Navigation time (simulation seconds)', 'navigation_time.png'),
            ('distanceM', 'Distance travelled (m)', 'travel_distance.png'),
            ('safetyScore', 'Mean safety proxy score', 'safety_score.png'),
            ('minClearanceM', 'Minimum LiDAR-derived clearance (m)', 'minimum_clearance.png'),
            ('recoveries', 'Reported recoveries', 'recoveries.png'),
        ):
            fig, ax = plt.subplots(figsize=(9, 4.5))
            configs = ('DMP', 'AMP', 'ADW', 'AMA')
            x = list(range(3))
            offsets = [-0.27, -0.09, 0.09, 0.27]
            for index, config in enumerate(configs):
                values = [lookup.get((config, scenario), {}).get(metric + '_mean') for scenario in SCENARIOS]
                ax.bar([pos + offsets[index] for pos in x],
                       [v if v is not None else float('nan') for v in values],
                       width=0.17, label=config)
            ax.set_xticks(x, ['S1 open', 'S2 doorway', 'S3 multiroom'])
            ax.set_ylabel(ylabel)
            ax.legend()
            ax.set_title(f'{ylabel} by navigation configuration')
            fig.tight_layout()
            fig.savefig(figures / filename, dpi=180)
            plt.close(fig)
        fig, ax = plt.subplots(figsize=(7, 4))
        horizon = ('ADW_T1', 'ADW', 'ADW_T2')
        ax.bar(['1.0 s', '1.5 s', '2.0 s'],
               [lookup.get((config, 'S2'), {}).get('minClearanceM_mean', float('nan')) for config in horizon])
        ax.set_ylabel('Mean minimum clearance (m)')
        ax.set_title('DWB horizon sensitivity — doorway scenario')
        fig.tight_layout()
        fig.savefig(figures / 'dwb_horizon_clearance.png', dpi=180)
        plt.close(fig)
        charts = '6 saved'
    except ImportError:
        charts = 'not generated (install python3-matplotlib)'

    counts = Counter(row['state'] for row in master)
    errors = sum(item['severity'] == 'ERROR' for item in audit)
    warnings = sum(item['severity'] == 'WARNING' for item in audit)
    report = [
        '# Wheelchair formal trial audit', '',
        f'Expected formal trials: {len(expected)}',
        f'Loaded formal trials: {len(master)}',
        f'Missing/unreadable formal trials: {len(missing)}',
        f'Navigation outcomes: {dict(counts)}',
        f'Audit errors: {errors}; warnings: {warnings}',
        f'Chart output: {charts}', '',
        'Infrastructure attempt ADW_T2_S2_R02 is excluded; its replacement '
        'ADW_T2_S2_R02_RETRY01 is treated as formal repetition R02.',
        'Missing CSV elapsed_sim_s uses activeNavigationWindow.elapsedSimSeconds only '
        'when available; whole-run /clock duration is never substituted.',
        'Time, distance and final-error means use successful navigation runs only; inspect metric _n columns.',
        'Recovery, safety and clearance means include all attempted navigation runs with valid readings.',
        'A high speed-dependent safety score does not establish collision safety.',
        'Clearance is LiDAR-derived, not independently validated physical clearance.',
        'A failed navigation attempt is retained in success rate; partial time/distance '
        'measurements are not comparable to completion metrics.', '',
        '## Missing trials', *(missing or ['None']), '',
        '## Additional directories excluded', *(extras or ['None']), '',
        '## Audit issues',
        *(f"[{entry['severity']}] {entry['trialId']}: {entry['issue']}" for entry in audit)
    ]
    (output / 'audit_report.md').write_text('\n'.join(report) + '\n', encoding='utf-8')
    print(f'Formal trials loaded: {len(master)}/42; successes: {counts["SUCCEEDED"]}; aborted: {counts["ABORTED"]}')
    print(f'Audit issues: {errors} errors, {warnings} warnings')
    print(f'Figures: {charts}')
    print(f'Files written to: {output}')
    if missing or errors:
        print('Review data_audit.csv before interpreting the figures.')


if __name__ == '__main__':
    main()