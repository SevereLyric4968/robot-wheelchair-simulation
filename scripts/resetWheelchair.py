#!/usr/bin/env python3

import argparse
import math
import re
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav2_msgs.srv import ClearEntireCostmap, SetInitialPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformListener


mapQos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

statusQos = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL
)

activeStatuses = {
    GoalStatus.STATUS_ACCEPTED,
    GoalStatus.STATUS_EXECUTING,
    GoalStatus.STATUS_CANCELING
}


def spinUntil(node, condition, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if condition():
            return True
    return condition()


def readOne(node, msgType, topic, timeout=5.0, qos=10):
    messages = []
    sub = node.create_subscription(msgType, topic, messages.append, qos)
    try:
        if not spinUntil(node, lambda: bool(messages), timeout):
            raise RuntimeError(f'No messages from {topic} within {timeout:.1f}s')
        return messages[-1]
    finally:
        node.destroy_subscription(sub)


def waitForSimClock(node, timeout=8.0):
    start = None
    def advancing():
        nonlocal start
        now = node.get_clock().now().nanoseconds
        if now <= 0:
            return False
        if start is None:
            start = now
            return False
        return now > start

    if not spinUntil(node, advancing, timeout):
        raise RuntimeError('Simulation clock not advancing. Check /clock.')


def checkNavGoals(node, args):
    serviceNames = {name for name, _ in node.get_service_names_and_types()}
    actionNames = ['/navigate_to_pose', '/navigate_through_poses']
    uncertain = []

    for action in actionNames:
        if f'{action}/_action/send_goal' not in serviceNames:
            continue

        topic = f'{action}/_action/status'
        try:
            msg = readOne(node, GoalStatusArray, topic, timeout=2.0, qos=statusQos)
        except RuntimeError:
            uncertain.append(action)
            continue

        active = [item for item in msg.status_list if item.status in activeStatuses]
        if active:
            raise RuntimeError(
                f'{action} has {len(active)} active/cancelling goal(s). '
                'Cancel them and wait for the action to finish.'
            )

    if uncertain:
        if not args.confirmIdle:
            raise RuntimeError(
                'Cannot confirm goal state for ' + ', '.join(uncertain) + '. '
                'If RViz shows no active goal and the robot is stationary, rerun '
                'with --confirm-idle. The action status topic alone cannot prove idleness.'
            )
        print('WARNING: No action status received from ' + ', '.join(uncertain))
        print('Proceeding based on explicit --confirm-idle acknowledgement.')

    print('No active goals reported by the available action status messages.')


def checkStationary(node, timeout=6.0):
    readings = []
    sub = node.create_subscription(
        Odometry, '/diff_drive_base_controller/odom', readings.append, 10
    )
    try:
        deadline = time.monotonic() + timeout
        lastCount = 0
        stable = 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.15)
            if len(readings) == lastCount:
                continue
            lastCount = len(readings)
            odom = readings[-1]
            lin = math.hypot(odom.twist.twist.linear.x, odom.twist.twist.linear.y)
            ang = abs(odom.twist.twist.angular.z)
            if lin >= 0.01 or ang >= 0.02:
                raise RuntimeError(
                    f'Wheelchair moving: linear={lin:.3f}m/s angular={ang:.3f}rad/s'
                )
            stable += 1
            if stable >= 5:
                return
        raise RuntimeError('Could not verify 5 stationary odometry samples.')
    finally:
        node.destroy_subscription(sub)


def checkMapClearance(node, args):
    grid = readOne(node, OccupancyGrid, '/map', timeout=5.0, qos=mapQos)
    info = grid.info
    width = info.width
    height = info.height
    if width == 0 or height == 0 or len(grid.data) != width * height:
        raise RuntimeError('Occupancy grid is empty or malformed.')

    ox = info.origin.position.x
    oy = info.origin.position.y
    q = info.origin.orientation
    mapYaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    cm = math.cos(-mapYaw)
    sm = math.sin(-mapYaw)
    robotYaw = math.radians(args.yaw)
    cr = math.cos(-robotYaw)
    sr = math.sin(-robotYaw)

    # Conservative rectangular footprint + margin, based on nav2_params.yaml.
    xMin, xMax = -0.52 - args.clearance, 0.65 + args.clearance
    yMin, yMax = -0.318 - args.clearance, 0.318 + args.clearance
    corners = []
    for xx in (xMin, xMax):
        for yy in (yMin, yMax):
            a = math.cos(robotYaw) * xx - math.sin(robotYaw) * yy + args.x
            b = math.sin(robotYaw) * xx + math.cos(robotYaw) * yy + args.y
            dx, dy = a - ox, b - oy
            corners.append((cm * dx - sm * dy, sm * dx + cm * dy))

    resolution = info.resolution
    ixMin = math.floor(min(x for x, _ in corners) / resolution)
    ixMax = math.floor(max(x for x, _ in corners) / resolution)
    iyMin = math.floor(min(y for _, y in corners) / resolution)
    iyMax = math.floor(max(y for _, y in corners) / resolution)

    if ixMin < 0 or iyMin < 0 or ixMax >= width or iyMax >= height:
        raise RuntimeError(
            'Requested wheelchair footprint/clearance extends outside saved map boundaries.'
        )

    for iy in range(iyMin, iyMax + 1):
        for ix in range(ixMin, ixMax + 1):
            # Occupancy cells are squares, so sample their centres.
            mx = (ix + 0.5) * resolution
            my = (iy + 0.5) * resolution
            wx = ox + math.cos(mapYaw) * mx - math.sin(mapYaw) * my
            wy = oy + math.sin(mapYaw) * mx + math.cos(mapYaw) * my
            dx, dy = wx - args.x, wy - args.y
            rx = cr * dx - sr * dy
            ry = sr * dx + cr * dy
            if xMin <= rx <= xMax and yMin <= ry <= yMax:
                cost = grid.data[iy * width + ix]
                if cost < 0 or cost >= args.occupiedThreshold:
                    reason = 'unknown' if cost < 0 else f'occupied ({cost})'
                    raise RuntimeError(
                        f'Reset footprint overlaps {reason} map cell ({ix}, {iy}). '
                        'Choose a clear, known-free pose.'
                    )
    print(f'Map clearance check passed (footprint + {args.clearance:.2f}m margin).')


def callService(node, serviceType, names, request, timeout=8.0):
    for name in names:
        client = node.create_client(serviceType, name)
        try:
            if not client.wait_for_service(timeout_sec=timeout):
                continue
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
            if not future.done() or future.exception() is not None or future.result() is None:
                raise RuntimeError(f'Service failed: {name}')
            return future.result()
        finally:
            node.destroy_client(client)
    raise RuntimeError(f'Service unavailable; tried: {", ".join(names)}')


def teleport(args):
    yaw = math.radians(args.yaw)
    request = (
        f'name: "{args.model}", '
        f'position: {{x: {args.x}, y: {args.y}, z: {args.z}}}, '
        f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2)}, '
        f'w: {math.cos(yaw / 2)}}}'
    )
    result = subprocess.run(
        [
            'gz', 'service', '-s', f'/world/{args.world}/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000', '--req', request
        ],
        capture_output=True, text=True, timeout=8
    )
    output = result.stdout + result.stderr
    if result.returncode != 0 or not re.search(r'\bdata:\s*true\b', output, re.IGNORECASE):
        raise RuntimeError(f'Gazebo teleport failed: {output.strip()}')


def getGazeboPose(args):
    # Read a single authoritative Gazebo pose update, not the ROS odometry estimate.
    candidates = [f'/world/{args.world}/pose/info',
                  f'/world/{args.world}/dynamic_pose/info']
    result = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, timeout=5)
    if result.returncode != 0:
        raise RuntimeError('Could not list Gazebo topics for ground-truth verification.')
    available = set(result.stdout.splitlines())
    topic = next((candidate for candidate in candidates if candidate in available), None)
    if topic is None:
        raise RuntimeError('No Gazebo pose/info topic found. Ground truth cannot be verified.')

    try:
        result = subprocess.run(
            ['gz', 'topic', '-e', '-t', topic, '-n', '1'],
            capture_output=True, text=True, timeout=7
        )
    except subprocess.TimeoutExpired:
        raise RuntimeError(f'Timed out waiting for Gazebo pose information from {topic}')
    if result.returncode != 0:
        raise RuntimeError(f'Could not read Gazebo pose information: {result.stderr.strip()}')

    # Pose_V messages contain repeated pose { ... } blocks.
    output = result.stdout
    for match in re.finditer(r'\bpose\s*\{', output):
        start = match.end() - 1
        depth = 0
        end = None
        for index in range(start, len(output)):
            if output[index] == '{':
                depth += 1
            elif output[index] == '}':
                depth -= 1
                if depth == 0:
                    end = index
                    break
        if end is None:
            continue
        block = output[start:end + 1]
        name = re.search(r'\bname:\s*"([^"]+)"', block)
        if name is None or name.group(1) != args.model:
            continue
        position = re.search(r'\bposition\s*\{([^{}]*)\}', block, re.S)
        orientation = re.search(r'\borientation\s*\{([^{}]*)\}', block, re.S)
        if position is None or orientation is None:
            continue
        def component(text, key, default=None):
            found = re.search(r'\b' + re.escape(key) + r':\s*([-+0-9.eE]+)', text)
            if found:
                return float(found.group(1))
            if default is not None:
                return default
            raise RuntimeError(f'Ground-truth pose missing {key}')
        p = position.group(1)
        q = orientation.group(1)
        qx, qy, qz, qw = [component(q, key, 0.0 if key != 'w' else 1.0)
                           for key in ('x', 'y', 'z', 'w')]
        yaw = math.atan2(2 * (qw * qz + qx * qy),
                         1 - 2 * (qy * qy + qz * qz))
        return component(p, 'x', 0.0), component(p, 'y', 0.0), yaw

    raise RuntimeError(f'Gazebo pose message on {topic} did not contain model {args.model!r}')


def verifyGroundTruth(args):
    x, y, yaw = getGazeboPose(args)
    positionError = math.hypot(x - args.x, y - args.y)
    yawError = abs(math.atan2(math.sin(yaw - math.radians(args.yaw)),
                              math.cos(yaw - math.radians(args.yaw))))
    if positionError > args.positionTolerance or yawError > math.radians(args.yawTolerance):
        raise RuntimeError(
            f'Gazebo pose outside tolerance: position={positionError:.3f}m, '
            f'yaw={math.degrees(yawError):.2f}deg'
        )
    print(f'Gazebo ground truth verified: position error={positionError:.3f}m, '
          f'yaw error={math.degrees(yawError):.2f}deg')


def getCostmapServices(node, args):
    names = [
        '/local_costmap/clear_entirely_local_costmap',
        '/global_costmap/clear_entirely_global_costmap'
    ]
    missing = []
    for name in names:
        client = node.create_client(ClearEntireCostmap, name)
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                missing.append(name)
        finally:
            node.destroy_client(client)

    if missing and not args.skipCostmapClear:
        raise RuntimeError('Costmap services did not become available: ' + ', '.join(missing) +
                           '. Check Nav2 and ROS_DOMAIN_ID, or use --skip-costmap-clear for manual tests.')
    if missing:
        print('WARNING: Costmap clearing skipped by request.')
        return []
    return names


def clearCostmaps(node, services):
    for name in services:
        callService(node, ClearEntireCostmap, [name], ClearEntireCostmap.Request(), timeout=8.0)
        print(f'Cleared {name}')


def initialiseAmcl(node, args):
    yaw = math.radians(args.yaw)
    request = SetInitialPose.Request()
    pose = request.pose
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.pose.position.x = args.x
    pose.pose.pose.position.y = args.y
    pose.pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.pose.orientation.w = math.cos(yaw / 2)
    pose.pose.covariance[0] = 0.05 ** 2
    pose.pose.covariance[7] = 0.05 ** 2
    pose.pose.covariance[35] = math.radians(5) ** 2

    callService(node, SetInitialPose, ['/set_initial_pose', '/amcl/set_initial_pose'], request)
    try:
        callService(
            node, Empty,
            ['/request_nomotion_update', '/amcl/request_nomotion_update'],
            Empty.Request(), timeout=3.0
        )
    except RuntimeError as exc:
        print(f'Warning: AMCL no-motion update unavailable: {exc}')


def verifyPose(node, args, timeout=12.0):
    buffer = Buffer()
    listener = TransformListener(buffer, node, spin_thread=False)
    deadline = time.monotonic() + timeout
    stable = 0
    lastError = 'No transform received'

    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.15)
        try:
            transform = buffer.lookup_transform('map', 'base_link', Time())
        except Exception as exc:
            lastError = str(exc)
            continue
        stamped = transform.header.stamp
        stampNs = stamped.sec * 1_000_000_000 + stamped.nanosec
        age = (node.get_clock().now().nanoseconds - stampNs) / 1e9
        if age > 3.0 or age < -2.0:
            lastError = f'Transform timestamp outside freshness limit (age={age:.2f}s)'
            stable = 0
            continue

        p = transform.transform.translation
        q = transform.transform.rotation
        measuredYaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        positionError = math.hypot(p.x - args.x, p.y - args.y)
        yawError = abs(math.atan2(math.sin(measuredYaw - math.radians(args.yaw)),
                                       math.cos(measuredYaw - math.radians(args.yaw))))
        lastError = f'position error={positionError:.3f}m, yaw error={math.degrees(yawError):.2f}deg'
        if positionError <= args.positionTolerance and yawError <= math.radians(args.yawTolerance):
            stable += 1
            if stable >= 3:
                print(f'Localisation verified: {lastError}')
                del listener
                return
        else:
            stable = 0
    del listener
    raise RuntimeError(f'AMCL pose verification failed: {lastError}')


def resetWheelchair(args):
    rclpy.init()
    node = Node('wheelchair_reset')
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    teleported = False

    try:
        print('Waiting for simulation clock...')
        waitForSimClock(node)
        print('Checking Nav2 goals...')
        checkNavGoals(node, args)
        print('Checking wheelchair is stationary...')
        checkStationary(node)
        print('Checking target pose against saved map...')
        checkMapClearance(node, args)
        print('Checking Nav2 costmap services...')
        costmapServices = getCostmapServices(node, args)
        print('Checking Gazebo ground-truth feed...')
        getGazeboPose(args)

        print(f'Teleporting to ({args.x:.3f}, {args.y:.3f}, {args.z:.3f}), yaw {args.yaw:.1f}deg...')
        teleport(args)
        teleported = True
        time.sleep(1.0)

        print('Verifying Gazebo ground truth...')
        verifyGroundTruth(args)
        print('Initialising AMCL...')
        initialiseAmcl(node, args)
        print('Verifying map -> base_link...')
        verifyPose(node, args)
        print('Clearing Nav2 costmaps...')
        clearCostmaps(node, costmapServices)
        print('Checking wheelchair remains stationary...')
        checkStationary(node)
        print('RESET VERIFIED. Check RViz sensor alignment before starting a trial.')
        print('Note: wheel-controller odometry is not reset by teleportation.')
    except Exception:
        if teleported:
            print('WARNING: Teleport occurred but full reset validation failed. Do not launch a goal.', file=sys.stderr)
        raise
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description='Reset wheelchair in Gazebo and verify AMCL pose')
    parser.add_argument('--x', type=float, required=True)
    parser.add_argument('--y', type=float, required=True)
    parser.add_argument('--yaw', type=float, required=True, help='Heading in degrees')
    parser.add_argument('--z', type=float, default=0.05)
    parser.add_argument('--world', default='empty')
    parser.add_argument('--confirm-idle', dest='confirmIdle', action='store_true',
                        help='Acknowledge no active RViz/Nav2 goal when action status is silent')
    parser.add_argument('--skip-costmap-clear', dest='skipCostmapClear', action='store_true',
                        help='Allow manual reset with Nav2 costmap services unavailable')
    parser.add_argument('--model', default='wheelchair')
    parser.add_argument('--clearance', type=float, default=0.05, help='Footprint inflation in metres')
    parser.add_argument('--occupied-threshold', dest='occupiedThreshold', type=int, default=50)
    parser.add_argument('--position-tolerance', dest='positionTolerance', type=float, default=0.05)
    parser.add_argument('--yaw-tolerance', dest='yawTolerance', type=float, default=5.0)
    args = parser.parse_args()

    if not all(math.isfinite(v) for v in (args.x, args.y, args.yaw, args.z)):
        parser.error('Pose values must be finite.')
    if not 0 <= args.clearance <= 1.0:
        parser.error('--clearance must be between 0 and 1 metre.')
    if not 1 <= args.occupiedThreshold <= 100:
        parser.error('--occupied-threshold must be 1..100.')
    if args.positionTolerance <= 0 or args.yawTolerance <= 0:
        parser.error('Pose tolerances must be positive.')

    try:
        resetWheelchair(args)
    except (RuntimeError, subprocess.TimeoutExpired, FileNotFoundError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()