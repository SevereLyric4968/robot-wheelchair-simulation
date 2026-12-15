#!/usr/bin/env python3

import argparse
import csv
import math
import os
import time
from datetime import datetime, timezone

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from pathlib import Path


class NavigationTester(Node):
    def __init__(self, args):
        super().__init__(
            'navigation_tester',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self.args = args
        self.actionClient = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.odomSub = self.create_subscription(
            Odometry, '/diff_drive_base_controller/odom', self.odomCallback, 10
        )
        self.lastOdom = None
        self.travelDistance = 0.0
        self.latestPose = None
        self.recoveries = 0
        self.lastFeedbackPrint = 0.0

    def odomCallback(self, msg):
        pos = msg.pose.pose.position
        if self.lastOdom is not None:
            step = math.hypot(pos.x - self.lastOdom[0], pos.y - self.lastOdom[1])
            if step < 0.5:  # ignore sudden odom resets
                self.travelDistance += step
        self.lastOdom = (pos.x, pos.y)

    def feedbackCallback(self, msg):
        feedback = msg.feedback
        self.latestPose = feedback.current_pose.pose
        self.recoveries = feedback.number_of_recoveries
        now = time.monotonic()
        if now - self.lastFeedbackPrint >= 2.0:
            self.get_logger().info(
                f'Remaining: {feedback.distance_remaining:.2f} m, '
                f'recoveries: {self.recoveries}'
            )
            self.lastFeedbackPrint = now

    def spinUntil(self, future, timeout=None):
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if timeout is not None and time.monotonic() - start >= timeout:
                return False
        return future.done()

    def runTrial(self):
        record = {
            'timestamp_utc': datetime.now(timezone.utc).isoformat(timespec='seconds'),
            'trial_id': self.args.trialId,
            'goal_x_m': self.args.x,
            'goal_y_m': self.args.y,
            'goal_yaw_deg': self.args.yaw,
            'status': 'ERROR',
            'elapsed_wall_s': '',
            'elapsed_sim_s': '',
            'travel_distance_m': '',
            'final_position_error_m': '',
            'final_heading_error_deg': '',
            'recoveries': 0,
            'nav2_error_code': '',
            'nav2_error_msg': '',
        }

        self.get_logger().info('Waiting for /navigate_to_pose ...')
        if not self.actionClient.wait_for_server(timeout_sec=15.0):
            record['status'] = 'SERVER_UNAVAILABLE'
            return record

        # receive an initial odometry sample before measuring travel
        startWait = time.monotonic()
        while self.lastOdom is None and time.monotonic() - startWait < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.lastOdom is None:
            self.get_logger().warn('No odometry received; distance may be incomplete')

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self.args.x
        goal.pose.pose.position.y = self.args.y
        goal.pose.pose.orientation.z = math.sin(math.radians(self.args.yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(math.radians(self.args.yaw) / 2.0)

        startWall = time.monotonic()
        startSim = self.get_clock().now().nanoseconds
        self.travelDistance = 0.0
        self.get_logger().info(
            f'Sending goal x={self.args.x:.2f}, y={self.args.y:.2f}, yaw={self.args.yaw:.1f}°'
        )
        sendFuture = self.actionClient.send_goal_async(
            goal, feedback_callback=self.feedbackCallback
        )
        if not self.spinUntil(sendFuture, timeout=15.0):
            record['status'] = 'SEND_TIMEOUT'
            return self.finishRecord(record, startWall, startSim)
        goalHandle = sendFuture.result()
        if not goalHandle.accepted:
            record['status'] = 'REJECTED'
            return self.finishRecord(record, startWall, startSim)

        self.get_logger().info('Goal accepted')
        resultFuture = goalHandle.get_result_async()
        if not self.spinUntil(resultFuture, timeout=self.args.timeout):
            self.get_logger().warn('Trial timed out; cancelling goal')
            cancelFuture = goalHandle.cancel_goal_async()
            self.spinUntil(cancelFuture, timeout=5.0)
            record['status'] = 'TIMEOUT'
        else:
            response = resultFuture.result()
            statusNames = {
                GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED',
            }
            record['status'] = statusNames.get(response.status, str(response.status))
            record['nav2_error_code'] = getattr(response.result, 'error_code', '')
            record['nav2_error_msg'] = getattr(response.result, 'error_msg', '')

        return self.finishRecord(record, startWall, startSim)

    def finishRecord(self, record, startWall, startSim):
        record['elapsed_wall_s'] = round(time.monotonic() - startWall, 3)
        endSim = self.get_clock().now().nanoseconds
        if endSim >= startSim and startSim > 0:
            record['elapsed_sim_s'] = round((endSim - startSim) / 1e9, 3)
        record['travel_distance_m'] = round(self.travelDistance, 3)
        record['recoveries'] = self.recoveries
        if self.latestPose is not None:
            pos = self.latestPose.position
            record['final_position_error_m'] = round(
                math.hypot(pos.x - self.args.x, pos.y - self.args.y), 3
            )
            quat = self.latestPose.orientation
            yaw = math.atan2(
                2 * (quat.w * quat.z + quat.x * quat.y),
                1 - 2 * (quat.y * quat.y + quat.z * quat.z),
            )
            diff = math.atan2(
                math.sin(yaw - math.radians(self.args.yaw)),
                math.cos(yaw - math.radians(self.args.yaw)),
            )
            record['final_heading_error_deg'] = round(abs(math.degrees(diff)), 2)
        return record


def main():
    parser = argparse.ArgumentParser(description='Run one Nav2 navigation trial and log a CSV row')
    parser.add_argument('--x', type=float, required=True, help='Goal x in map frame, metres')
    parser.add_argument('--y', type=float, required=True, help='Goal y in map frame, metres')
    parser.add_argument('--yaw', type=float, default=0.0, help='Final heading in degrees')
    parser.add_argument('--trial-id', dest='trialId', default='trial_001')
    parser.add_argument('--timeout', type=float, default=120.0, help='Wall-clock seconds')
    parser.add_argument('--output', default=os.path.expanduser('~/ros2_ws/results/navigation_trials.csv'))parser.add_argument(
    '--output',
    default=str(Path(__file__).resolve().parent.parent / 'results' / 'navigation_trials.csv')
    )
    args = parser.parse_args()
    rclpy.init()
    node = NavigationTester(args)
    try:
        record = node.runTrial()
        os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
        fileExists = os.path.isfile(args.output) and os.path.getsize(args.output) > 0
        with open(args.output, 'a', newline='') as file:
            writer = csv.DictWriter(file, fieldnames=list(record))
            if not fileExists:
                writer.writeheader()
            writer.writerow(record)
        node.get_logger().info(f"Trial {record['status']}; CSV: {args.output}")
        node.get_logger().info(str(record))
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted; no trial row saved')
    finally:
        node.destroy_node()

if __name__ == '__main__':
    main()
