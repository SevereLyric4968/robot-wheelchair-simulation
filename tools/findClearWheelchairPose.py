#!/usr/bin/env python3

import argparse
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def getMap(node, timeout=10.0):
    maps = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sub = node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
    try:
        deadline = time.monotonic() + timeout
        while not maps and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not maps:
            raise RuntimeError('No /map received. Start the domestic map server first.')
        return maps[-1]
    finally:
        node.destroy_subscription(sub)


def isClear(grid, x, y, yawDeg, clearance, threshold):
    info = grid.info
    resolution = info.resolution
    width, height = info.width, info.height
    ox, oy = info.origin.position.x, info.origin.position.y
    q = info.origin.orientation
    mapYaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                        1 - 2 * (q.y * q.y + q.z * q.z))
    mapCos, mapSin = math.cos(mapYaw), math.sin(mapYaw)
    yaw = math.radians(yawDeg)
    c, s = math.cos(yaw), math.sin(yaw)

    xMin, xMax = -0.52 - clearance, 0.65 + clearance
    yMin, yMax = -0.318 - clearance, 0.318 + clearance

    corners = []
    for xx in (xMin, xMax):
        for yy in (yMin, yMax):
            wx = x + c * xx - s * yy
            wy = y + s * xx + c * yy
            dx, dy = wx - ox, wy - oy
            mx = mapCos * dx + mapSin * dy
            my = -mapSin * dx + mapCos * dy
            corners.append((mx, my))

    ixMin = math.floor(min(p[0] for p in corners) / resolution)
    ixMax = math.floor(max(p[0] for p in corners) / resolution)
    iyMin = math.floor(min(p[1] for p in corners) / resolution)
    iyMax = math.floor(max(p[1] for p in corners) / resolution)

    if ixMin < 0 or iyMin < 0 or ixMax >= width or iyMax >= height:
        return False

    for iy in range(iyMin, iyMax + 1):
        for ix in range(ixMin, ixMax + 1):
            mx = (ix + 0.5) * resolution
            my = (iy + 0.5) * resolution
            wx = ox + mapCos * mx - mapSin * my
            wy = oy + mapSin * mx + mapCos * my
            dx, dy = wx - x, wy - y
            rx = c * dx + s * dy
            ry = -s * dx + c * dy
            if xMin <= rx <= xMax and yMin <= ry <= yMax:
                cost = grid.data[iy * width + ix]
                if cost < 0 or cost >= threshold:
                    return False
    return True


def main():
    parser = argparse.ArgumentParser(
        description='Find wheelchair start poses that pass the live occupancy-map footprint check. Does not teleport.')
    parser.add_argument('--x', type=float, default=3.6)
    parser.add_argument('--y', type=float, default=-1.3)
    parser.add_argument('--yaw', type=float, default=90.0)
    parser.add_argument('--radius', type=float, default=2.0)
    parser.add_argument('--step', type=float, default=0.2)
    parser.add_argument('--clearance', type=float, default=0.05)
    parser.add_argument('--occupied-threshold', type=int, default=65)
    parser.add_argument('--max-results', type=int, default=12)
    args = parser.parse_args()
    if args.radius <= 0 or args.step <= 0 or args.max_results < 1:
        parser.error('radius, step and max-results must be positive')

    rclpy.init()
    node = Node('wheelchair_pose_finder')
    try:
        print('Reading active /map...', flush=True)
        grid = getMap(node)
        info = grid.info
        print(f'Map: {info.width} x {info.height}, resolution {info.resolution:.3f} m')
        print(f'Searching around ({args.x:.2f}, {args.y:.2f}), yaw {args.yaw:.1f} deg')
        print('Checking footprint 1.17 x 0.636 m with clearance ' + f'{args.clearance:.2f} m')
        count = math.ceil(args.radius / args.step)
        candidates = []
        for ix in range(-count, count + 1):
            for iy in range(-count, count + 1):
                dx, dy = ix * args.step, iy * args.step
                distance = math.hypot(dx, dy)
                if distance > args.radius + 1e-9:
                    continue
                x, y = args.x + dx, args.y + dy
                if isClear(grid, x, y, args.yaw, args.clearance, args.occupied_threshold):
                    candidates.append((distance, x, y))

        candidates.sort(key=lambda item: (round(item[0], 8), item[1], item[2]))
        if not candidates:
            print('No valid poses found. Increase --radius or choose a different search centre.')
            return 1
        print(f'Found {len(candidates)} map-clear poses. Nearest {min(args.max_results, len(candidates))}:')
        for index, (distance, x, y) in enumerate(candidates[:args.max_results], start=1):
            print(f'{index:2d}. x={x:6.2f} y={y:6.2f} yaw={args.yaw:6.1f} deg  offset={distance:.2f} m')
        print('\nThese only pass the saved-map check; verify the chosen pose with resetWheelchair.py and RViz.')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())