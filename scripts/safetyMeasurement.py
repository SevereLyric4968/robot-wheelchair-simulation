#!/usr/bin/env python3

import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from tf2_ros import Buffer, TransformException, TransformListener


def clamp(value, minimum=0.0, maximum=1.0):
    return min(maximum, max(minimum, value))


def calculateScore(clearance, linearSpeed, angularSpeed, safeDistance, maxSpeed, maxTurn):
    distancePenalty = clamp(1.0 - clearance / safeDistance)
    speedFraction = clamp(abs(linearSpeed) / maxSpeed)
    turnFraction = clamp(abs(angularSpeed) / maxTurn)

    velocityPenalty = distancePenalty * speedFraction
    turningPenalty = turnFraction * speedFraction
    totalPenalty = 0.30 * distancePenalty + 0.45 * velocityPenalty + 0.25 * turningPenalty

    return {
        'distancePenalty': distancePenalty,
        'velocityPenalty': velocityPenalty,
        'turningPenalty': turningPenalty,
        'risk': clamp(totalPenalty),
        'score': 100.0 * (1.0 - clamp(totalPenalty))
    }


def scanClearance(scan, transform, halfLength, halfWidth):
    q = transform.transform.rotation
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if norm < 1e-9:
        raise ValueError('Invalid transform quaternion')
    qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    # Rotation's first two columns. Project 2D scan points into base_link.
    r00 = 1 - 2 * (qy * qy + qz * qz)
    r01 = 2 * (qx * qy - qz * qw)
    r10 = 2 * (qx * qy + qz * qw)
    r11 = 1 - 2 * (qx * qx + qz * qz)
    tx = transform.transform.translation.x
    ty = transform.transform.translation.y

    nearest = math.inf
    validCount = 0
    insideCount = 0
    angle = scan.angle_min
    for distance in scan.ranges:
        if math.isfinite(distance) and scan.range_min <= distance <= scan.range_max:
            sx = distance * math.cos(angle)
            sy = distance * math.sin(angle)
            x = r00 * sx + r01 * sy + tx
            y = r10 * sx + r11 * sy + ty
            dx = max(abs(x) - halfLength, 0.0)
            dy = max(abs(y) - halfWidth, 0.0)
            clearance = math.hypot(dx, dy)
            nearest = min(nearest, clearance)
            validCount += 1
            if clearance < 1e-6:
                insideCount += 1
        angle += scan.angle_increment
    return nearest, validCount, insideCount


class SafetyMeasurement(Node):
    def __init__(self, args):
        super().__init__('safety_measurement')
        self.set_parameters([
            rclpy.parameter.Parameter(
                'use_sim_time',
                rclpy.Parameter.Type.BOOL,
                True
            )
        ])
        self.args = args
        self.scan = None
        self.odom = None
        self.scanReceived = None
        self.odomReceived = None
        self.lastWarning = 0.0
        self.sampleCount = 0
        self.invalidCount = 0
        self.lastStatus = None

        self.tfBuffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tfListener = TransformListener(self.tfBuffer, self)
        self.create_subscription(LaserScan, args.scanTopic, self.onScan, qos_profile_sensor_data)
        self.create_subscription(Odometry, args.odomTopic, self.onOdom, qos_profile_sensor_data)
        self.scorePublisher = self.create_publisher(Float32, '/wheelchair/safety_score', 10)
        self.riskPublisher = self.create_publisher(Float32, '/wheelchair/safety_risk', 10)
        self.clearancePublisher = self.create_publisher(Float32, '/wheelchair/obstacle_clearance', 10)
        self.validPublisher = self.create_publisher(Float32, '/wheelchair/safety_valid', 10)
        self.create_timer(1.0 / args.rate, self.sample)

        args.output.parent.mkdir(parents=True, exist_ok=True)
        self.logFile = args.output.open('x', encoding='utf-8')
        self.get_logger().info(f'Recording safety measurements to {args.output}')
        self.get_logger().info(f'Scan: {args.scanTopic}, odom: {args.odomTopic}, base frame: {args.baseFrame}')

    def onScan(self, msg):
        self.scan = msg
        self.scanReceived = time.monotonic()

    def onOdom(self, msg):
        self.odom = msg
        self.odomReceived = time.monotonic()

    def writeRow(self, row):
        self.logFile.write(json.dumps(row, allow_nan=False) + '\n')
        self.logFile.flush()

    def sample(self):
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds / 1e9
        row = {'simTime': round(stamp, 6), 'wallTimeUtc': time.time(),
               'valid': False, 'reason': None}
        reason = None
        if self.scan is None or self.odom is None:
            reason = 'waiting_for_scan_or_odom'
        elif now - self.scanReceived > self.args.maxAge:
            reason = 'stale_scan'
        elif now - self.odomReceived > self.args.maxAge:
            reason = 'stale_odom'
        else:
            try:
                # Latest TF is appropriate for fixed laser mounts; scans are not deskewed.
                transform = self.tfBuffer.lookup_transform(
                    self.args.baseFrame, self.scan.header.frame_id, Time())
                clearance, count, inside = scanClearance(
                    self.scan, transform, self.args.length / 2, self.args.width / 2)
                if count < self.args.minReturns:
                    reason = 'insufficient_valid_lidar_returns'
                else:
                    linearSpeed = self.odom.twist.twist.linear.x
                    angularSpeed = self.odom.twist.twist.angular.z
                    if not math.isfinite(linearSpeed) or not math.isfinite(angularSpeed):
                        reason = 'invalid_odometry_velocity'
                    else:
                        metrics = calculateScore(clearance, linearSpeed, angularSpeed,
                                                 self.args.safeDistance, self.args.maxSpeed,
                                                 self.args.maxTurn)
                        row.update({'valid': True,
                                    'clearanceM': round(clearance, 6),
                                    'linearSpeedMps': round(linearSpeed, 6),
                                    'angularSpeedRadps': round(angularSpeed, 6),
                                    'lidarReturns': count,
                                    'returnsInsideFootprint': inside,
                                    'scanFrame': self.scan.header.frame_id,
                                    'odomChildFrame': self.odom.child_frame_id,
                                    **{key: round(value, 6) for key, value in metrics.items()}})
                        self.scorePublisher.publish(Float32(data=float(metrics['score'])))
                        self.riskPublisher.publish(Float32(data=float(metrics['risk'])))
                        self.clearancePublisher.publish(Float32(data=float(clearance)))
                        self.sampleCount += 1
            except (TransformException, ValueError) as error:
                reason = f'transform_error: {error}'
        if reason:
            row['reason'] = reason
            self.invalidCount += 1
            if reason != self.lastStatus or now - self.lastWarning > 10:
                self.get_logger().warn(f'Safety measurement invalid: {reason}')
                self.lastWarning = now
        elif self.sampleCount % max(1, int(self.args.rate * 5)) == 0:
            self.get_logger().info(
                f"Clearance {row['clearanceM']:.2f} m, speed {row['linearSpeedMps']:.2f} m/s, "
                f"score {row['score']:.1f}/100")
        self.lastStatus = reason
        self.validPublisher.publish(Float32(data=0.0 if reason else 1.0))
        self.writeRow(row)

    def close(self):
        self.logFile.close()
        self.get_logger().info(
            f'Saved {self.sampleCount} valid and {self.invalidCount} invalid samples.')


def main():
    parser = argparse.ArgumentParser(description='LiDAR + odometry safety measurement, no actuation.')
    parser.add_argument('--output', type=Path, required=True, help='New JSONL log path (must not already exist)')
    parser.add_argument('--scan-topic', dest='scanTopic', default='/scan_merged')
    parser.add_argument('--odom-topic', dest='odomTopic', default='/diff_drive_base_controller/odom')
    parser.add_argument('--base-frame', dest='baseFrame', default='base_link')
    parser.add_argument('--length', type=float, default=1.17, help='Footprint length in metres')
    parser.add_argument('--width', type=float, default=0.636, help='Footprint width in metres')
    parser.add_argument('--safe-distance', dest='safeDistance', type=float, default=0.6)
    parser.add_argument('--max-speed', dest='maxSpeed', type=float, default=0.2)
    parser.add_argument('--max-turn', dest='maxTurn', type=float, default=0.4)
    parser.add_argument('--rate', type=float, default=5.0)
    parser.add_argument('--max-age', dest='maxAge', type=float, default=0.8)
    parser.add_argument('--min-returns', dest='minReturns', type=int, default=3)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    for key in ('length', 'width', 'safeDistance', 'maxSpeed', 'maxTurn', 'rate', 'maxAge'):
        value = getattr(args, key)
        if not math.isfinite(value) or value <= 0:
            parser.error(f'--{key} must be positive and finite')
    if args.minReturns < 1:
        parser.error('--min-returns must be >= 1')
    if args.output.expanduser().exists():
        parser.error(f'Output already exists: {args.output}')
    args.output = args.output.expanduser().resolve()
    rclpy.init()
    node = None
    try:
        node = SafetyMeasurement(args)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()