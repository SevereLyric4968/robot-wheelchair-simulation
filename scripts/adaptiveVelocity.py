#!/usr/bin/env python3

import argparse
import math
import time

import rclpy
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from std_msgs.msg import Float32


def clamp(value, lower, upper):
    return min(upper, max(lower, value))


class AdaptiveVelocity(Node):
    def __init__(self, args):
        super().__init__('adaptive_velocity')
        self.args = args
        self.latestRisk = None
        self.latestValid = False
        self.riskReceived = None
        self.validReceived = None
        self.currentLimit = args.maxSpeed
        self.lastUpdate = time.monotonic()
        self.lastPrint = 0.0
        self.lastState = None

        self.create_subscription(Float32, args.riskTopic, self.onRisk, 10)
        self.create_subscription(Float32, args.validTopic, self.onValid, 10)
        self.limitPublisher = self.create_publisher(SpeedLimit, args.limitTopic, 10)
        self.create_timer(1.0 / args.rate, self.updateLimit)
        self.get_logger().info(
            f'Reading {args.riskTopic} and {args.validTopic}; publishing to {args.limitTopic}')
        self.get_logger().info(
            f'Speed range {args.minSpeed:.3f}-{args.maxSpeed:.3f} m/s; '
            f'failsafe cap {args.staleSpeed:.3f} m/s (NOT an emergency stop)')

    def onRisk(self, msg):
        self.latestRisk = msg.data
        self.riskReceived = time.monotonic()

    def onValid(self, msg):
        self.latestValid = math.isfinite(msg.data) and msg.data >= 0.5
        self.validReceived = time.monotonic()

    def updateLimit(self):
        now = time.monotonic()
        riskFresh = self.riskReceived is not None and now - self.riskReceived <= self.args.maxAge
        validFresh = self.validReceived is not None and now - self.validReceived <= self.args.maxAge
        valid = (riskFresh and validFresh and self.latestValid and
                 self.latestRisk is not None and math.isfinite(self.latestRisk) and
                 0.0 <= self.latestRisk <= 1.0)
        state = 'valid' if valid else 'stale_or_invalid'

        if valid:
            # Conservative cap, but leave room for Nav2 to manoeuvre.
            target = clamp(self.args.maxSpeed * (1.0 - self.latestRisk),
                           self.args.minSpeed, self.args.maxSpeed)
        else:
            target = self.args.staleSpeed

        elapsed = min(max(now - self.lastUpdate, 0.0), 1.0)
        self.lastUpdate = now
        if valid:
            change = target - self.currentLimit
            rate = self.args.increaseRate if change > 0.0 else self.args.decreaseRate
            self.currentLimit += clamp(change, -rate * elapsed, rate * elapsed)
        else:
            # Do not slowly ramp down when sensor information is lost.
            self.currentLimit = min(self.currentLimit, target)

        self.currentLimit = clamp(self.currentLimit, min(self.args.staleSpeed, self.args.minSpeed),
                                  self.args.maxSpeed)
        message = SpeedLimit()
        message.percentage = False
        message.speed_limit = float(self.currentLimit)
        self.limitPublisher.publish(message)

        if state != self.lastState or now - self.lastPrint >= 5.0:
            riskText = f'{self.latestRisk:.3f}' if valid else 'unavailable'
            self.get_logger().info(
                f'State {state}, risk {riskText}, speed cap {self.currentLimit:.3f} m/s')
            self.lastPrint = now
        self.lastState = state


def main():
    parser = argparse.ArgumentParser(description='Experimental Nav2 risk-aware speed limiter')
    parser.add_argument('--risk-topic', dest='riskTopic', default='/wheelchair/safety_risk')
    parser.add_argument('--valid-topic', dest='validTopic', default='/wheelchair/safety_valid')
    parser.add_argument('--limit-topic', dest='limitTopic', default='/speed_limit')
    parser.add_argument('--max-speed', dest='maxSpeed', type=float, default=0.2)
    parser.add_argument('--min-speed', dest='minSpeed', type=float, default=0.06)
    parser.add_argument('--stale-speed', dest='staleSpeed', type=float, default=0.04)
    parser.add_argument('--max-age', dest='maxAge', type=float, default=0.8)
    parser.add_argument('--rate', type=float, default=5.0)
    parser.add_argument('--increase-rate', dest='increaseRate', type=float, default=0.04)
    parser.add_argument('--decrease-rate', dest='decreaseRate', type=float, default=0.15)
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])

    values = (args.maxSpeed, args.minSpeed, args.staleSpeed, args.maxAge,
              args.rate, args.increaseRate, args.decreaseRate)
    if not all(math.isfinite(value) and value > 0 for value in values):
        parser.error('All numeric parameters must be positive and finite')
    if not 0 < args.staleSpeed <= args.minSpeed <= args.maxSpeed:
        parser.error('Require 0 < stale-speed <= min-speed <= max-speed')

    rclpy.init()
    node = AdaptiveVelocity(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()