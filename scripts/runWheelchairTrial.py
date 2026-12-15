#!/usr/bin/env python3

import argparse
import csv
import datetime
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import threading
import time


def readTrialRows(csvPath, trialId):
    if not csvPath.is_file():
        return []
    with csvPath.open('r', newline='', encoding='utf-8') as csvFile:
        reader = csv.DictReader(csvFile)
        if not reader.fieldnames or 'trial_id' not in reader.fieldnames:
            raise RuntimeError(f'Missing trial_id column in {csvPath}')
        return [row for row in reader if row.get('trial_id') == trialId]


def runCommand(command, logPath, timeout, clockMonitor=None):
    started = time.monotonic()
    output = []
    lineEvents = []
    timedOut = False
    interrupted = False
    process = subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, bufsize=1, start_new_session=True
    )

    def readOutput(logFile):
        for line in process.stdout:
            receivedWall = time.monotonic()
            if 'Goal accepted' in line or re.search(r'Trial (?:SUCCEEDED|FAILED|ABORTED|CANCELED|CANCELLED|TIMEOUT)', line):
                lineEvents.append((receivedWall, line.strip()))
            print(line, end='', flush=True)
            logFile.write(line)
            logFile.flush()
            output.append(line)

    with logPath.open('w', encoding='utf-8') as logFile:
        reader = threading.Thread(target=readOutput, args=(logFile,), daemon=True)
        reader.start()
        if clockMonitor:
            clockMonitor.startRecording()
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            timedOut = True
            print(f'ERROR: Command exceeded {timeout:.0f}s wall-time timeout.', flush=True)
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        except KeyboardInterrupt:
            interrupted = True
            print('\nInterrupted. Stopping trial client.', flush=True)
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        finally:
            if clockMonitor:
                clockMonitor.stopRecording()
            reader.join(timeout=2)

    return {
        'returnCode': process.returncode,
        'timedOut': timedOut,
        'interrupted': interrupted,
        'wallSeconds': round(time.monotonic() - started, 3),
        'output': ''.join(output),
        'lineEvents': lineEvents
    }


class ClockMonitor:
    def __init__(self):
        import rclpy
        from rosgraph_msgs.msg import Clock
        from nav_msgs.msg import Path as RosPath
        from nav_msgs.msg import Odometry
        from nav2_msgs.msg import SpeedLimit
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('wheelchair_trial_clock_monitor')
        self.lock = threading.Lock()
        self.latest = None
        self.recording = False
        self.samples = []
        self.paths = []
        self.pathErrors = []
        self.speedLimits = []
        self.speedTopic = '/wheelchair/adaptive_speed_limit'
        self.lastSpeedReceived = None
        self.odomSamples = []
        self.lastOdom = None
        self.stopEvent = threading.Event()
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE
        self.subscription = self.node.create_subscription(Clock, '/clock', self.onClock, qos)
        self.odomSubscription = self.node.create_subscription(
            Odometry, '/diff_drive_base_controller/odom', self.onOdom, qos
        )
        pathQos = QoSProfile(depth=20)
        pathQos.reliability = ReliabilityPolicy.RELIABLE
        pathQos.durability = DurabilityPolicy.VOLATILE
        self.pathSubscriptions = [
            self.node.create_subscription(
                RosPath, topic, lambda msg, source=topic: self.onPath(msg, source), pathQos
            ) for topic in ('/plan', '/plan_smoothed')
        ]
        self.speedSubscription = self.node.create_subscription(
            SpeedLimit, self.speedTopic, self.onSpeedLimit, pathQos
        )
        self.thread = threading.Thread(target=self.spin, daemon=True)
        self.thread.start()

    def onClock(self, msg):
        simTime = msg.clock.sec + msg.clock.nanosec * 1e-9
        wallTime = time.monotonic()
        with self.lock:
            self.latest = (wallTime, simTime)
            if self.recording:
                self.samples.append((wallTime, simTime))

    def onOdom(self, msg):
        sample = {
            'wallMonotonic': time.monotonic(),
            'simSeconds': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
            'linearMps': math.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y),
            'angularRadps': abs(msg.twist.twist.angular.z)
        }
        with self.lock:
            self.lastOdom = sample
            self.odomSamples.append(sample)
            if len(self.odomSamples) > 2000:
                del self.odomSamples[:500]

    def verifyStationary(self, timeout=8.0, stableSeconds=1.5,
                         maxLinearMps=0.015, maxAngularRadps=0.03,
                         maxAgeSeconds=0.75):
        # Only fresh odometry counts. A quiet topic is not proof of a stopped robot.
        started = time.monotonic()
        deadline = started + timeout
        stableSince = None
        inspected = []
        lastSeen = None
        while time.monotonic() < deadline:
            with self.lock:
                latest = dict(self.lastOdom) if self.lastOdom else None
            now = time.monotonic()
            if latest and latest['wallMonotonic'] >= started and latest['wallMonotonic'] != lastSeen:
                lastSeen = latest['wallMonotonic']
                inspected.append(latest)
                stopped = (latest['linearMps'] <= maxLinearMps and
                           latest['angularRadps'] <= maxAngularRadps)
                stableSince = (stableSince if stopped and stableSince is not None
                               else latest['wallMonotonic'] if stopped else None)
            if latest is None or now - latest['wallMonotonic'] > maxAgeSeconds:
                stableSince = None
            if stableSince is not None and now - stableSince >= stableSeconds:
                status = 'STATIONARY'
                break
            time.sleep(0.05)
        else:
            now = time.monotonic()
            if not inspected or latest is None or now - latest['wallMonotonic'] > maxAgeSeconds:
                status = 'ODOMETRY_UNVERIFIED'
            else:
                status = 'MOVEMENT_NOT_SETTLED'
        return {
            'status': status,
            'verified': status == 'STATIONARY',
            'elapsedWallSeconds': round(time.monotonic() - started, 3),
            'stableSecondsRequired': stableSeconds,
            'linearThresholdMps': maxLinearMps,
            'angularThresholdRadps': maxAngularRadps,
            'maxOdomAgeWallSeconds': maxAgeSeconds,
            'samplesObserved': len(inspected),
            'maximumObservedLinearMps': round(max((v['linearMps'] for v in inspected), default=0.0), 5) if inspected else None,
            'maximumObservedAngularRadps': round(max((v['angularRadps'] for v in inspected), default=0.0), 5) if inspected else None,
            'lastSample': inspected[-1] if inspected else None,
            'note': 'Wheel odometry only; this cannot prove that Nav2 has no active action goals.'
        }

    def onPath(self, msg, source):
        with self.lock:
            if not self.recording:
                return
            simTime = self.latest[1] if self.latest else None

        try:
            points = [
                {
                    'x': pose.pose.position.x,
                    'y': pose.pose.position.y,
                    'z': pose.pose.position.z,
                    'qx': pose.pose.orientation.x,
                    'qy': pose.pose.orientation.y,
                    'qz': pose.pose.orientation.z,
                    'qw': pose.pose.orientation.w
                }
                for pose in msg.poses
            ]
            pathLength = sum(
                math.hypot(b['x'] - a['x'], b['y'] - a['y'])
                for a, b in zip(points, points[1:])
            )
            event = {
                'source': source,
                'receivedUtc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
                'receivedSimSeconds': simTime,
                'headerStampSeconds': msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                'frameId': msg.header.frame_id,
                'poseCount': len(points),
                'lengthMeters': round(pathLength, 5),
                'poses': points
            }
            with self.lock:
                if self.recording:
                    self.paths.append(event)
        except Exception as error:
            with self.lock:
                self.pathErrors.append(str(error))

    def onSpeedLimit(self, msg):
        now = time.monotonic()
        with self.lock:
            simTime = self.latest[1] if self.latest else None
            self.lastSpeedReceived = now
            if self.recording:
                self.speedLimits.append({
                    'receivedSimSeconds': simTime,
                    'receivedUtc': time.time(),
                    'speedLimitMps': float(msg.speed_limit),
                    'percentage': bool(msg.percentage)
                })

    def waitForSpeedLimits(self, timeout=8.0, process=None):
        deadline = time.monotonic() + timeout
        with self.lock:
            previous = self.lastSpeedReceived
        while time.monotonic() < deadline:
            if process is not None and process.poll() is not None:
                raise RuntimeError('Adaptive node exited before publishing speed limits')
            with self.lock:
                received = self.lastSpeedReceived
            if received is not None and received != previous and time.monotonic() - received < 1.0:
                return
            time.sleep(0.1)
        raise RuntimeError('No new adaptive speed-limit messages received')

    def saveSpeedLimits(self, path, startSim=None, endSim=None, minMessages=3):
        with self.lock:
            events = list(self.speedLimits)
        if startSim is not None and endSim is not None:
            events = [event for event in events if event['receivedSimSeconds'] is not None
                      and startSim <= event['receivedSimSeconds'] <= endSim]
        path.write_text(json.dumps({'topic': self.speedTopic, 'events': events}, indent=2) + '\n',
                        encoding='utf-8')
        speeds = [event['speedLimitMps'] for event in events
                  if not event['percentage'] and math.isfinite(event['speedLimitMps'])
                  and 0 < event['speedLimitMps'] <= 0.2 + 1e-5]
        gaps = [b['receivedSimSeconds'] - a['receivedSimSeconds']
                for a, b in zip(events, events[1:])
                if a['receivedSimSeconds'] is not None and b['receivedSimSeconds'] is not None]
        startGap = events[0]['receivedSimSeconds'] - startSim if events and startSim is not None else None
        endGap = endSim - events[-1]['receivedSimSeconds'] if events and endSim is not None else None
        return {'file': path.name, 'messages': len(events), 'validAbsoluteMessages': len(speeds),
                'minimumSpeedLimitMps': min(speeds) if speeds else None,
                'maximumSpeedLimitMps': max(speeds) if speeds else None,
                'meanSpeedLimitMps': round(sum(speeds) / len(speeds), 5) if speeds else None,
                'maxMessageGapSimSeconds': round(max(gaps), 3) if gaps else None,
                'firstMessageDelaySimSeconds': round(startGap, 3) if startGap is not None else None,
                'lastMessageGapSimSeconds': round(endGap, 3) if endGap is not None else None,
                'valid': startSim is not None and endSim is not None and
                         len(speeds) >= minMessages and len(speeds) == len(events) and
                         (not gaps or max(gaps) < 1.5) and
                         startGap is not None and startGap < 1.5 and
                         endGap is not None and endGap < 1.5}

    def savePaths(self, path):
        with self.lock:
            events = list(self.paths)
            errors = list(self.pathErrors)
        counts = {topic: 0 for topic in ('/plan', '/plan_smoothed')}
        stats = {}
        for topic in counts:
            lengths = [event['lengthMeters'] for event in events if event['source'] == topic]
            counts[topic] = len(lengths)
            stats[topic] = {
                'messages': len(lengths),
                'firstLengthMeters': lengths[0] if lengths else None,
                'lastLengthMeters': lengths[-1] if lengths else None,
                'minimumLengthMeters': min(lengths) if lengths else None,
                'maximumLengthMeters': max(lengths) if lengths else None
            }
        data = {
            'description': 'Path publications captured during navigation client execution; not all publications imply a route change.',
            'topics': ['/plan', '/plan_smoothed'],
            'events': events,
            'errors': errors
        }
        path.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
        return {'file': path.name, 'topics': stats, 'recordingErrors': errors}

    def spin(self):
        while not self.stopEvent.is_set():
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def waitForClock(self, timeout=8.0):
        deadline = time.monotonic() + timeout
        with self.lock:
            initial = self.latest
        while time.monotonic() < deadline:
            time.sleep(0.1)
            with self.lock:
                current = self.latest
            if initial is None and current:
                initial = current
            elif current and initial and current[1] > initial[1]:
                return
        raise RuntimeError('Could not observe advancing /clock before navigation.')

    def startRecording(self):
        with self.lock:
            self.samples = []
            self.paths = []
            self.pathErrors = []
            self.speedLimits = []
            self.recording = True

    def stopRecording(self):
        with self.lock:
            self.recording = False

    def summary(self):
        with self.lock:
            samples = self.samples.copy()
        result = {
            'clockSamples': len(samples),
            'elapsedSimSeconds': None,
            'averageRtf': None,
            'clockWallSpanSeconds': None,
            'largestClockGapWallSeconds': None,
            'clockResetDetected': False
        }
        if len(samples) < 2:
            return result
        gaps = [b[0] - a[0] for a, b in zip(samples, samples[1:])]
        jumps = [b[1] - a[1] for a, b in zip(samples, samples[1:])]
        result['largestClockGapWallSeconds'] = round(max(gaps), 3)
        if any(delta < -1e-6 for delta in jumps):
            result['clockResetDetected'] = True
            return result
        wall = samples[-1][0] - samples[0][0]
        sim = samples[-1][1] - samples[0][1]
        result['elapsedSimSeconds'] = round(sim, 3)
        result['clockWallSpanSeconds'] = round(wall, 3)
        result['averageRtf'] = round(sim / wall, 3) if wall > 0 else None
        return result

    def close(self):
        self.stopEvent.set()
        self.thread.join(timeout=2)
        self.node.destroy_node()
        self.rclpy.shutdown()



def stopSafetyProcess(process, timeout=6):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
    return process.returncode


def waitForSafetyReadiness(process, path, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError(f'Safety node exited early with code {process.returncode}. See safety_node.log')
        if path.exists():
            try:
                with path.open('r', encoding='utf-8') as file:
                    for line in file:
                        if line.strip() and json.loads(line).get('valid') is True:
                            return
            except (OSError, json.JSONDecodeError):
                pass
        time.sleep(0.2)
    raise RuntimeError(f'No valid safety measurement within {timeout:g}s. See safety_node.log')


def summarizeSafety(path, startSim, endSim, maxGapSeconds=0.5, lowScoreThreshold=70.0):
    result = {
        'file': path.name,
        'windowStartSimSeconds': startSim,
        'windowEndSimSeconds': endSim,
        'validSamples': 0,
        'invalidSamples': 0,
        'validSamplePercent': None,
        'meanSafetyScoreTimeWeighted': None,
        'minimumSafetyScore': None,
        'minimumClearanceMeters': None,
        'meanClearanceMetersTimeWeighted': None,
        'timeBelowScoreThresholdSeconds': None,
        'lowScoreThreshold': lowScoreThreshold,
        'coveredSimSeconds': 0.0,
        'validCoveredSimSeconds': 0.0,
        'unmeasuredSimGapsSeconds': 0.0,
        'invalidReasons': {},
        'recordingError': None
    }
    if not path.exists():
        result['recordingError'] = 'Safety log not created'
        return result
    rows = []
    try:
        with path.open('r', encoding='utf-8') as file:
            for line in file:
                if not line.strip():
                    continue
                row = json.loads(line)
                simTime = row.get('simTime')
                if isinstance(simTime, (float, int)) and startSim <= simTime <= endSim:
                    rows.append(row)
    except (OSError, ValueError) as error:
        result['recordingError'] = str(error)
        return result

    valid = [row for row in rows if row.get('valid') is True]
    invalid = [row for row in rows if row.get('valid') is not True]
    result['validSamples'] = len(valid)
    result['invalidSamples'] = len(invalid)
    result['validSamplePercent'] = round(100 * len(valid) / len(rows), 2) if rows else None
    for row in invalid:
        reason = row.get('reason') or 'unspecified'
        result['invalidReasons'][reason] = result['invalidReasons'].get(reason, 0) + 1
    if not valid:
        result['recordingError'] = 'No valid samples within navigation window'
        return result

    result['minimumSafetyScore'] = min(row['score'] for row in valid)
    result['minimumClearanceMeters'] = min(row['clearanceM'] for row in valid)

    scoreArea = clearanceArea = belowArea = validTime = totalTime = 0.0
    gaps = 0.0
    for a, b in zip(rows, rows[1:]):
        delta = b.get('simTime', 0) - a.get('simTime', 0)
        if not math.isfinite(delta) or delta <= 0:
            continue
        # Don't treat missing scan intervals as known, valid measurements.
        if delta > maxGapSeconds:
            gaps += delta
            continue
        totalTime += delta
        if a.get('valid') is True and b.get('valid') is True:
            validTime += delta
            scoreArea += delta * (a['score'] + b['score']) / 2
            clearanceArea += delta * (a['clearanceM'] + b['clearanceM']) / 2
            belowArea += delta * (
                (1 if a['score'] < lowScoreThreshold else 0) +
                (1 if b['score'] < lowScoreThreshold else 0)
            ) / 2

    result['coveredSimSeconds'] = round(totalTime, 3)
    result['validCoveredSimSeconds'] = round(validTime, 3)
    result['unmeasuredSimGapsSeconds'] = round(gaps, 3)
    if validTime > 0:
        result['meanSafetyScoreTimeWeighted'] = round(scoreArea / validTime, 3)
        result['meanClearanceMetersTimeWeighted'] = round(clearanceArea / validTime, 4)
        result['timeBelowScoreThresholdSeconds'] = round(belowArea, 3)
    else:
        result['recordingError'] = 'Not enough continuous valid samples for time-weighted metrics'
    return result



configChecks = {
    'AMA': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': True, 'controller': 'nav2_mppi_controller::MPPIController',
        'maxSpeed': 0.2, 'speedLimitTopic': '/wheelchair/adaptive_speed_limit'
    },
    'DMP': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': False, 'controller': 'nav2_mppi_controller::MPPIController',
        'maxSpeed': 0.2
    },
    'AMP': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': True, 'controller': 'nav2_mppi_controller::MPPIController',
        'maxSpeed': 0.2
    },
    'ADW': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': True, 'controller': 'dwb_core::DWBLocalPlanner',
        'simTime': 1.5
    },
    'ADW_T1': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': True, 'controller': 'dwb_core::DWBLocalPlanner',
        'simTime': 1.0
    },
    'ADW_T2': {
        'planner': 'nav2_navfn_planner::NavfnPlanner',
        'astar': True, 'controller': 'dwb_core::DWBLocalPlanner',
        'simTime': 2.0
    }
}


def getRosParameter(nodeName, parameterName, timeout=12):
    command = ['ros2', 'param', 'get', nodeName, parameterName]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
    except (FileNotFoundError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f'Cannot query {nodeName} {parameterName}: {error}') from error
    output = result.stdout.strip()
    if result.returncode != 0 or 'Parameter not set' in output or 'not set' in output.lower():
        raise RuntimeError(
            f'Cannot read {nodeName} {parameterName}: {output or result.stderr.strip()}'
        )
    if ' value is: ' not in output:
        raise RuntimeError(f'Unexpected ROS parameter response for {parameterName}: {output}')
    kind, value = output.split(' value is: ', 1)
    kind = kind.strip().lower()
    value = value.strip()
    if kind == 'boolean':
        if value.lower() not in ('true', 'false'):
            raise RuntimeError(f'Invalid boolean parameter {parameterName}: {output}')
        return value.lower() == 'true'
    if kind in ('double', 'integer'):
        return float(value)
    if kind == 'string':
        return value
    raise RuntimeError(f'Unsupported parameter type for {parameterName}: {output}')


def verifyNav2Config(label):
    expected = configChecks.get(label)
    if expected is None:
        raise RuntimeError(
            f'Unknown config label {label!r}. Supported: {", ".join(configChecks)}.'
        )

    queries = {
        'planner': ('/planner_server', 'GridBased.plugin'),
        'astar': ('/planner_server', 'GridBased.use_astar'),
        'controller': ('/controller_server', 'FollowPath.plugin')
    }
    if 'maxSpeed' in expected:
        queries['maxSpeed'] = ('/controller_server', 'FollowPath.vx_max')
    if 'simTime' in expected:
        queries['simTime'] = ('/controller_server', 'FollowPath.sim_time')
    queries['speedLimitTopic'] = ('/controller_server', 'speed_limit_topic')

    observed = {}
    for key, (nodeName, parameterName) in queries.items():
        observed[key] = getRosParameter(nodeName, parameterName)

    mismatches = []
    if label != 'AMA':
        expected = {**expected, 'speedLimitTopic': 'speed_limit'}
    for key, wanted in expected.items():
        actual = observed[key]
        matches = (math.isclose(actual, wanted, rel_tol=0, abs_tol=1e-5)
                   if isinstance(wanted, float) else actual == wanted)
        if not matches:
            mismatches.append(f'{key}: expected {wanted!r}, got {actual!r}')
    if mismatches:
        raise RuntimeError('Nav2 configuration mismatch: ' + '; '.join(mismatches))
    return {'label': label, 'expected': expected, 'observed': observed,
            'plannerControllerVerified': True,
            'velocityStrategyNote': ('AMA requires a runner-managed adaptive node and verified speed-limit messages.'
                                     if label == 'AMA' else 'Fixed-speed configuration checked; other external modifiers not ruled out.')}




def clockAtWall(wallTime, clockSamples, maxGap=0.75):
    # Map an observed log line to Gazebo time using the recorded /clock samples.
    for (wallA, simA), (wallB, simB) in zip(clockSamples, clockSamples[1:]):
        if wallA <= wallTime <= wallB:
            delta = wallB - wallA
            if delta <= 0 or delta > maxGap or simB < simA:
                return None
            return simA + (wallTime - wallA) * (simB - simA) / delta
    return None


def parseNavigationWindow(lineEvents, clockSamples):
    # rclpy's printed INFO timestamps may use system time, not /clock.
    # Capture output arrival using monotonic time and interpolate against /clock.
    accepted = next((wall for wall, line in lineEvents if 'Goal accepted' in line), None)
    completed = next((wall for wall, line in reversed(lineEvents)
                      if re.search(r'Trial (?:SUCCEEDED|FAILED|ABORTED|CANCELED|CANCELLED|TIMEOUT)', line)), None)
    if accepted is None or completed is None or completed <= accepted:
        return None
    startSim = clockAtWall(accepted, clockSamples)
    endSim = clockAtWall(completed, clockSamples)
    if startSim is None or endSim is None or not 0 < endSim - startSim < 10000:
        return None
    return {
        'startSimSeconds': round(startSim, 6),
        'endSimSeconds': round(endSim, 6),
        'elapsedSimSeconds': round(endSim - startSim, 3),
        'source': 'Goal acceptance/result stdout observed in monotonic wall time, interpolated against /clock',
        'timingUncertaintyNote': 'Output buffering and callback scheduling can shift boundaries slightly.'
    }


def checkTopicEndpoints(topic):
    command = ['ros2', 'topic', 'info', topic, '-v']
    result = subprocess.run(command, capture_output=True, text=True, timeout=12)
    if result.returncode != 0:
        raise RuntimeError('Cannot inspect adaptive topic endpoints: ' + result.stderr.strip())
    publishers = re.search(r'Publisher count:\s*(\d+)', result.stdout)
    subscribers = re.search(r'Subscription count:\s*(\d+)', result.stdout)
    if not publishers or not subscribers:
        raise RuntimeError('Unrecognised ROS topic info output')
    return int(publishers.group(1)), int(subscribers.group(1)), result.stdout

def verifyAdaptiveEndpoints(process, logPath, timeout=10.0):
    deadline = time.monotonic() + timeout
    lastGraph = ''
    lastError = ''
    while time.monotonic() < deadline:
        if process.poll() is not None:
            tail = logPath.read_text(encoding='utf-8', errors='replace')[-2500:] if logPath.exists() else ''
            raise RuntimeError(
                f'Adaptive node exited during startup (code {process.returncode}). '
                f'Check {logPath}.\n{tail}'
            )
        try:
            publishers, subscribers, graph = checkTopicEndpoints('/wheelchair/adaptive_speed_limit')
            lastGraph = graph
            publisherSection, subscriberSection = graph.split('Subscription count:', 1)
            if (publishers == 1 and subscribers >= 2
                    and 'Node name: adaptive_velocity' in publisherSection
                    and 'Node name: controller_server' in subscriberSection
                    and 'Node name: wheelchair_trial_clock_monitor' in subscriberSection):
                if process.poll() is None:
                    return
            lastError = f'{publishers} publisher(s), {subscribers} subscriber(s)'
        except (RuntimeError, ValueError) as error:
            lastError = str(error)
        time.sleep(0.3)
    tail = logPath.read_text(encoding='utf-8', errors='replace')[-2500:] if logPath.exists() else ''
    raise RuntimeError(
        'Adaptive endpoints were not verified after retrying for '
        f'{timeout:.0f}s. Last graph: {lastError}.\n{lastGraph}\n'
        f'Adaptive node log tail ({logPath}):\n{tail}'
    )


def classifyNavigation(navigation, csvStatus):
    if navigation['timedOut']:
        return 'TIMEOUT'
    if navigation['interrupted']:
        return 'INTERRUPTED'
    if navigation['returnCode'] != 0:
        return 'NAVIGATION_CLIENT_ERROR'
    if csvStatus == 'SUCCEEDED':
        return 'SUCCEEDED'
    if csvStatus in ('FAILED', 'ABORTED', 'CANCELED', 'CANCELLED', 'TIMEOUT'):
        return csvStatus
    return 'OUTCOME_UNVERIFIED'


def writeSummary(path, summary):
    path.write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')


def loadScenario(path, scenarioId, workspace):
    try:
        import yaml
    except ImportError as error:
        raise RuntimeError('PyYAML is required to load scenarios (python3-yaml).') from error
    if not path.is_file():
        raise RuntimeError(f'Scenario file not found: {path}')
    with path.open('r', encoding='utf-8') as file:
        data = yaml.safe_load(file)
    if not isinstance(data, dict) or not isinstance(data.get('scenarios'), dict):
        raise RuntimeError('Invalid scenario YAML: expected scenarios mapping.')
    if data.get('frame_id', 'map') != 'map':
        raise RuntimeError('Scenario frame must be map.')
    if data.get('angle_unit', 'degrees') != 'degrees':
        raise RuntimeError('Scenario yaw must be in degrees.')
    scenario = data['scenarios'].get(scenarioId)
    if not isinstance(scenario, dict):
        raise RuntimeError(f'Unknown scenario {scenarioId}. Available: {", ".join(data["scenarios"])}')
    poses = {}
    for name in ('start', 'goal'):
        pose = scenario.get(name)
        if not isinstance(pose, dict):
            raise RuntimeError(f'Scenario {scenarioId} is missing {name} pose.')
        try:
            values = {key: float(pose[key]) for key in ('x', 'y', 'yaw')}
        except (KeyError, TypeError, ValueError) as error:
            raise RuntimeError(f'Invalid {name} pose for {scenarioId}: {error}') from error
        if not all(math.isfinite(value) for value in values.values()):
            raise RuntimeError(f'Non-finite {name} pose in {scenarioId}.')
        poses[name] = values
    mapPath = data.get('map_file')
    if not isinstance(mapPath, str) or not mapPath.strip():
        raise RuntimeError('Missing map_file in scenario YAML.')
    return poses, {'mapId': data.get('map_id'), 'mapFile': str(workspace / mapPath),
                   'scenarioDescription': scenario.get('description', '')}


def main():
    parser = argparse.ArgumentParser(
        description='Verified wheelchair reset + one navigation trial, with /clock and CSV outcomes.'
    )
    parser.add_argument('--trial-id', required=True)
    parser.add_argument('--scenario', help='Scenario ID in domestic_scenarios.yaml')
    parser.add_argument('--scenario-file', type=Path, help='Override scenario YAML path')
    parser.add_argument('--start-x', type=float)
    parser.add_argument('--start-y', type=float)
    parser.add_argument('--start-yaw', type=float, help='Degrees')
    parser.add_argument('--goal-x', type=float)
    parser.add_argument('--goal-y', type=float)
    parser.add_argument('--goal-yaw', type=float, help='Degrees')
    parser.add_argument('--config-label', required=True,
                        help='DMP, AMP, ADW, ADW_T1, ADW_T2, or AMA. Active parameters checked before moving.')
    parser.add_argument('--confirm-idle', action='store_true',
                        help='Only use after manually confirming no Nav2 goals are active')
    parser.add_argument('--reset-timeout', type=float, default=90.0)
    parser.add_argument('--navigation-timeout', type=float, default=180.0)
    parser.add_argument('--workspace', type=Path, default=Path.home() / 'ros2_ws')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()

    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]{0,99}', args.trial_id):
        parser.error('--trial-id must contain only letters, digits, _, - or .')
    if args.reset_timeout <= 0 or args.navigation_timeout <= 0:
        parser.error('Timeouts must be positive')

    workspace = args.workspace.expanduser().resolve()
    scenarioMeta = {}
    if args.scenario:
        if any(value is not None for value in (
            args.start_x, args.start_y, args.start_yaw,
            args.goal_x, args.goal_y, args.goal_yaw
        )):
            parser.error('With --scenario, do not supply manual start/goal coordinates.')
        scenarioPath = (args.scenario_file or
                        workspace / 'experiments' / 'configs' / 'domestic_scenarios.yaml')
        try:
            poses, scenarioMeta = loadScenario(scenarioPath.expanduser(), args.scenario, workspace)
        except RuntimeError as error:
            parser.error(str(error))
        args.start_x, args.start_y, args.start_yaw = poses['start'].values()
        args.goal_x, args.goal_y, args.goal_yaw = poses['goal'].values()
    else:
        if args.scenario_file:
            parser.error('--scenario-file requires --scenario')
        if any(value is None for value in (args.goal_x, args.goal_y, args.goal_yaw)):
            parser.error('Manual mode requires --goal-x, --goal-y and --goal-yaw')
        args.start_x = 0.0 if args.start_x is None else args.start_x
        args.start_y = 0.0 if args.start_y is None else args.start_y
        args.start_yaw = 0.0 if args.start_yaw is None else args.start_yaw
    poseValues = (args.start_x, args.start_y, args.start_yaw,
                  args.goal_x, args.goal_y, args.goal_yaw)
    if not all(math.isfinite(value) for value in poseValues):
        parser.error('All pose values must be finite')

    resetScript = workspace / 'scripts' / 'resetWheelchair.py'
    navScript = workspace / 'scripts' / 'navigationTester.py'
    safetyScript = workspace / 'scripts' / 'safetyMeasurement.py'
    adaptiveScript = workspace / 'scripts' / 'adaptiveVelocity.py'
    navCsv = workspace / 'results' / 'navigation_trials.csv'
    resultDir = workspace / 'results' / 'trial_runs' / args.trial_id

    resetCommand = [sys.executable, '-u', str(resetScript),
                    '--x', str(args.start_x), '--y', str(args.start_y), '--yaw', str(args.start_yaw)]
    if args.confirm_idle:
        resetCommand.append('--confirm-idle')
    navCommand = [sys.executable, '-u', str(navScript),
                  '--x', str(args.goal_x), '--y', str(args.goal_y),
                  '--yaw', str(args.goal_yaw), '--trial-id', args.trial_id,
                  '--output', str(navCsv)]

    print('Nav2 configuration (user supplied):', args.config_label)
    if args.scenario:
        print('Scenario:', args.scenario, 'map:', scenarioMeta['mapId'])
    print('Nav2 configuration will be checked against live parameters before reset.')
    print('Reset:', ' '.join(resetCommand))
    print('Navigate:', ' '.join(navCommand))
    print('Safety logger:', safetyScript)
    if args.config_label == 'AMA':
        print('Adaptive controller:', adaptiveScript, '-> /wheelchair/adaptive_speed_limit')
    if args.dry_run:
        print('DRY RUN: No reset, goal, or files created.')
        return 0

    scripts = (resetScript, navScript, safetyScript) + ((adaptiveScript,) if args.config_label == 'AMA' else ())
    for script in scripts:
        if not script.is_file():
            print(f'ERROR: Script not found: {script}', file=sys.stderr)
            return 2
    if resultDir.exists():
        print(f'ERROR: Trial output already exists: {resultDir}', file=sys.stderr)
        return 2
    try:
        if readTrialRows(navCsv, args.trial_id):
            print('ERROR: This trial ID already occurs in navigation_trials.csv; choose a fresh ID.', file=sys.stderr)
            return 2
    except Exception as error:
        print(f'ERROR: Cannot inspect navigation CSV: {error}', file=sys.stderr)
        return 2

    print('\n=== Live Nav2 configuration verification ===', flush=True)
    try:
        verifiedConfig = verifyNav2Config(args.config_label)
    except RuntimeError as error:
        print(f'ABORT: {error}', file=sys.stderr)
        print('No reset or navigation goal sent.', file=sys.stderr)
        return 2
    print('Planner, controller and selected parameters verified:', verifiedConfig['observed'])
    print('Note:', verifiedConfig['velocityStrategyNote'])
    if args.config_label == 'AMA':
        try:
            pubCount, subCount, graph = checkTopicEndpoints('/wheelchair/adaptive_speed_limit')
            if pubCount != 0:
                raise RuntimeError(f'Adaptive topic already has {pubCount} publisher(s). Stop the manually running adaptive node.')
            if subCount != 1 or 'Node name: controller_server' not in graph:
                raise RuntimeError('Expected exactly one controller_server subscriber to adaptive topic.')
        except Exception as error:
            print(f'ABORT: {error}; no reset or navigation goal sent.', file=sys.stderr)
            return 2

    resultDir.mkdir(parents=True)
    summaryPath = resultDir / 'run_summary.json'
    summary = {
        'trialId': args.trial_id,
        'createdUtc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'configLabel': args.config_label,
        'configVerified': True,
        'configVerification': verifiedConfig,
        'scenarioId': args.scenario,
        **scenarioMeta,
        'startPose': {'x': args.start_x, 'y': args.start_y, 'yawDeg': args.start_yaw},
        'goalPose': {'x': args.goal_x, 'y': args.goal_y, 'yawDeg': args.goal_yaw},
        'manualIdleAcknowledgement': args.confirm_idle,
        'state': 'STARTED'
    }
    writeSummary(summaryPath, summary)

    print('\n=== Reset and validation ===', flush=True)
    reset = runCommand(resetCommand, resultDir / 'reset.log', args.reset_timeout)
    summary['reset'] = {key: value for key, value in reset.items() if key != 'output'}
    summary['resetVerified'] = (
        reset['returnCode'] == 0 and not reset['timedOut'] and
        not reset['interrupted'] and 'RESET VERIFIED.' in reset['output']
    )
    if not summary['resetVerified']:
        summary['state'] = 'RESET_FAILED'
        writeSummary(summaryPath, summary)
        print('ABORT: Reset was not verified; no navigation goal sent.')
        return 1

    clockMonitor = None
    try:
        clockMonitor = ClockMonitor()
        clockMonitor.waitForClock()
    except Exception as error:
        summary['state'] = 'CLOCK_UNAVAILABLE'
        summary['clockError'] = str(error)
        writeSummary(summaryPath, summary)
        print(f'ABORT: {error}')
        if clockMonitor:
            clockMonitor.close()
        return 1

    print('\n=== Safety measurement startup ===', flush=True)
    safetyPath = resultDir / 'safety.jsonl'
    safetyLogPath = resultDir / 'safety_node.log'
    safetyCommand = [sys.executable, '-u', str(safetyScript), '--output', str(safetyPath),
                     '--ros-args', '-p', 'use_sim_time:=true']
    safetyProcess = None
    try:
        with safetyLogPath.open('w', encoding='utf-8') as safetyLog:
            safetyProcess = subprocess.Popen(safetyCommand, stdout=safetyLog,
                                             stderr=subprocess.STDOUT, start_new_session=True)
        waitForSafetyReadiness(safetyProcess, safetyPath)
        print('Safety measurement ready (at least one valid sample).', flush=True)
    except Exception as error:
        if safetyProcess is not None:
            stopSafetyProcess(safetyProcess)
        summary['state'] = 'SAFETY_UNAVAILABLE'
        summary['safetyRecording'] = {'error': str(error), 'logFile': safetyLogPath.name}
        writeSummary(summaryPath, summary)
        clockMonitor.close()
        print(f'ABORT: {error}; no navigation goal sent.', flush=True)
        return 1

    adaptiveProcess = None
    adaptiveLogPath = resultDir / 'adaptive_node.log'
    if args.config_label == 'AMA':
        print('\n=== Adaptive control startup ===', flush=True)
        adaptiveCommand = [sys.executable, '-u', str(adaptiveScript), '--limit-topic',
                           '/wheelchair/adaptive_speed_limit', '--ros-args', '-p', 'use_sim_time:=true']
        try:
            with adaptiveLogPath.open('w', encoding='utf-8') as adaptiveLog:
                adaptiveProcess = subprocess.Popen(adaptiveCommand, stdout=adaptiveLog,
                                                   stderr=subprocess.STDOUT, start_new_session=True)
            clockMonitor.waitForSpeedLimits(process=adaptiveProcess)
            verifyAdaptiveEndpoints(adaptiveProcess, adaptiveLogPath)
            print('Adaptive speed-limit publication verified.', flush=True)
        except Exception as error:
            if adaptiveProcess is not None:
                stopSafetyProcess(adaptiveProcess)
            stopSafetyProcess(safetyProcess)
            clockMonitor.close()
            summary['state'] = 'ADAPTIVE_UNAVAILABLE'
            summary['adaptiveError'] = str(error)
            writeSummary(summaryPath, summary)
            print(f'ABORT: {error}; no navigation goal sent.', flush=True)
            return 1

    print('\n=== Navigation trial ===', flush=True)
    navigation = None
    try:
        navigation = runCommand(navCommand, resultDir / 'navigation.log',
                                args.navigation_timeout, clockMonitor=clockMonitor)
    finally:
        print('\n=== Post-navigation stationary verification ===', flush=True)
        try:
            summary['postNavigationStationary'] = clockMonitor.verifyStationary()
        except Exception as error:
            summary['postNavigationStationary'] = {
                'status': 'CHECK_ERROR', 'verified': False, 'error': str(error)
            }
        endCheck = summary['postNavigationStationary']
        print(f"Stationary check: {endCheck['status']}", flush=True)
        if not endCheck['verified']:
            print('WARNING: Stationarity not verified. Inspect active goals and odometry before any reset.', flush=True)
        summary['simClock'] = clockMonitor.summary()
        navWindow = parseNavigationWindow(navigation['lineEvents'], clockMonitor.samples.copy()) if navigation else None
        summary['activeNavigationWindow'] = navWindow
        try:
            summary['pathRecording'] = clockMonitor.savePaths(resultDir / 'paths.json')
        except Exception as error:
            summary['pathRecording'] = {'error': str(error)}
            print(f'WARNING: Could not save path recording: {error}', flush=True)
        if args.config_label == 'AMA':
            try:
                summary['speedLimitRecording'] = clockMonitor.saveSpeedLimits(
                    resultDir / 'speed_limits.json',
                    navWindow['startSimSeconds'] if navWindow else None,
                    navWindow['endSimSeconds'] if navWindow else None)
            except Exception as error:
                summary['speedLimitRecording'] = {'valid': False, 'error': str(error)}
            summary['adaptiveProcessAliveAtEnd'] = adaptiveProcess.poll() is None
            summary['adaptiveProcessReturnCode'] = stopSafetyProcess(adaptiveProcess)
            summary['adaptiveLogFile'] = adaptiveLogPath.name
        clockMonitor.close()
        summary['safetyProcessAliveAtEnd'] = safetyProcess.poll() is None
        summary['safetyProcessReturnCode'] = stopSafetyProcess(safetyProcess)
        if navWindow:
            summary['safetyRecording'] = summarizeSafety(
                safetyPath, navWindow['startSimSeconds'], navWindow['endSimSeconds'])
        else:
            summary['safetyRecording'] = {'recordingError': 'Cannot identify goal acceptance/result interval'}
        summary['safetyRecording']['logFile'] = safetyLogPath.name

    summary['navigation'] = {key: value for key, value in navigation.items() if key not in ('output', 'lineEvents')}
    try:
        rows = readTrialRows(navCsv, args.trial_id)
        if len(rows) == 1:
            summary['navigationMetrics'] = rows[0]
        elif len(rows) > 1:
            summary['csvError'] = 'Duplicate trial ID in CSV: cannot classify unambiguously.'
        else:
            summary['csvError'] = 'No matching row in navigation_trials.csv.'
    except Exception as error:
        summary['csvError'] = str(error)

    csvStatus = (summary.get('navigationMetrics') or {}).get('status', '').upper()
    summary['state'] = classifyNavigation(navigation, csvStatus)

    if args.config_label == 'AMA' and (not summary.get('adaptiveProcessAliveAtEnd')
                                      or not summary.get('speedLimitRecording', {}).get('valid')
                                      or not summary.get('safetyProcessAliveAtEnd')
                                      or summary.get('safetyRecording', {}).get('recordingError')):
        summary['adaptiveDataError'] = 'Adaptive process exited or speed-limit recording invalid'
    summary['navigationOutcomeSource'] = 'navigation_trials.csv' if 'navigationMetrics' in summary else None
    summary['rawNavigationOutcome'] = summary['state']
    if args.config_label == 'AMA' and summary.get('adaptiveDataError'):
        summary['state'] = 'ADAPTIVE_UNVERIFIED'
    if not summary.get('postNavigationStationary', {}).get('verified'):
        summary['outcomeBeforeStationaryCheck'] = summary['state']
        summary['state'] = 'POST_NAVIGATION_NOT_STATIONARY'
    summary['navigationSuccessVerified'] = summary['state'] == 'SUCCEEDED'
    summary['averageRtf'] = summary['simClock']['averageRtf']
    summary['elapsedSimSecondsMeasured'] = summary['simClock']['elapsedSimSeconds']
    writeSummary(summaryPath, summary)

    print(f'\nSaved logs and summary to {resultDir}')
    print('Trial outcome:', summary['state'])
    print('Post-navigation stationary:', summary['postNavigationStationary']['status'])
    print('Simulation time (runner /clock):', summary['elapsedSimSecondsMeasured'], 's')
    print('Average RTF:', summary['averageRtf'])
    if 'topics' in summary.get('pathRecording', {}):
        print('Recorded paths:', {topic: info['messages'] for topic, info in summary['pathRecording']['topics'].items()})
    safetyStats = summary.get('safetyRecording', {})
    print('Safety:', safetyStats.get('validSamples'), 'valid samples,',
          'mean score:', safetyStats.get('meanSafetyScoreTimeWeighted'),
          'minimum clearance:', safetyStats.get('minimumClearanceMeters'))
    if args.config_label == 'AMA':
        print('Adaptive speed limits:', summary.get('speedLimitRecording', {}))
    if safetyStats.get('recordingError'):
        print('WARNING: Safety measurements incomplete:', safetyStats['recordingError'])
    if summary['state'] == 'POST_NAVIGATION_NOT_STATIONARY':
        print('WARNING: Do not reset or start another trial until you confirm idle Nav2 goals and a stopped robot.')
    if summary['state'] in ('TIMEOUT', 'INTERRUPTED'):
        print('WARNING: Nav2 goal may still be active. Cancel it before another reset.')
    return 0 if summary['state'] == 'SUCCEEDED' else 1


if __name__ == '__main__':
    sys.exit(main())