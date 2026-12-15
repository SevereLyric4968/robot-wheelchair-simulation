#!/usr/bin/env python3

import importlib.util
import shlex
import subprocess
import sys
import unittest
from pathlib import Path

root = Path(__file__).resolve().parents[1]
scriptPath = root / 'scripts' / 'runWheelchairTrial.py'
spec = importlib.util.spec_from_file_location('runWheelchairTrial', scriptPath)
trialRunner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(trialRunner)


class TrialRunnerTests(unittest.TestCase):
    def testNavigationOutcomes(self):
        cases = [
            ({'returnCode': 0, 'timedOut': False, 'interrupted': False}, 'SUCCEEDED', 'SUCCEEDED'),
            ({'returnCode': 0, 'timedOut': False, 'interrupted': False}, 'ABORTED', 'ABORTED'),
            ({'returnCode': 0, 'timedOut': False, 'interrupted': False}, '', 'OUTCOME_UNVERIFIED'),
            ({'returnCode': 1, 'timedOut': False, 'interrupted': False}, 'SUCCEEDED', 'NAVIGATION_CLIENT_ERROR'),
            ({'returnCode': -2, 'timedOut': False, 'interrupted': True}, '', 'INTERRUPTED'),
            ({'returnCode': -2, 'timedOut': True, 'interrupted': False}, '', 'TIMEOUT'),
        ]
        for navigation, csvStatus, expected in cases:
            with self.subTest(expected=expected):
                self.assertEqual(trialRunner.classifyNavigation(navigation, csvStatus), expected)

    def checkDryRun(self, extraArgs):
        command = [
            sys.executable, str(scriptPath), '--workspace', str(root),
            '--trial-id', 'CHECK_001', '--config-label', 'AMP', '--dry-run',
            *extraArgs
        ]
        result = subprocess.run(command, text=True, capture_output=True, cwd=root)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('DRY RUN:', result.stdout)
        lines = result.stdout.splitlines()
        navLine = next(line for line in lines if line.startswith('Navigate: '))
        resetLine = next(line for line in lines if line.startswith('Reset: '))
        return shlex.split(navLine[len('Navigate: '):]), shlex.split(resetLine[len('Reset: '):])

    def getArgument(self, command, name):
        return command[command.index(name) + 1]

    def testScenarioGoalYawAndCsvPaths(self):
        cases = [
            ('S1_open_room', -10.0, -10.0),
            ('S2_doorway', 163.0, 163.0),
            ('S3_multiroom', 133.0, 90.0),
        ]
        for scenario, goalYaw, startYaw in cases:
            with self.subTest(scenario=scenario):
                navCommand, resetCommand = self.checkDryRun(['--scenario', scenario])
                self.assertEqual(float(self.getArgument(navCommand, '--yaw')), goalYaw)
                self.assertEqual(float(self.getArgument(resetCommand, '--yaw')), startYaw)
                self.assertEqual(
                    Path(self.getArgument(navCommand, '--output')),
                    root / 'results' / 'navigation_trials.csv'
                )

    def testManualGoalYaw(self):
        navCommand, resetCommand = self.checkDryRun([
            '--start-x', '0', '--start-y', '0', '--start-yaw', '45',
            '--goal-x', '2', '--goal-y', '0.4', '--goal-yaw', '-75'
        ])
        self.assertEqual(float(self.getArgument(navCommand, '--yaw')), -75.0)
        self.assertEqual(float(self.getArgument(resetCommand, '--yaw')), 45.0)


if __name__ == '__main__':
    unittest.main()
