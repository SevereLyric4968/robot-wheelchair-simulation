import math
import subprocess
import argparse

parser = argparse.ArgumentParser()

parser.add_argument("x", type=float)
parser.add_argument("y", type=float)
parser.add_argument("z", type=float)
parser.add_argument("roll", type=float)
parser.add_argument("pitch", type=float)
parser.add_argument("yaw", type=float)

args = parser.parse_args()

roll = math.radians(args.roll)
pitch = math.radians(args.pitch)
yaw = math.radians(args.yaw)

cr = math.cos(roll / 2)
sr = math.sin(roll / 2)
cp = math.cos(pitch / 2)
sp = math.sin(pitch / 2)
cy = math.cos(yaw / 2)
sy = math.sin(yaw / 2)

qx = sr * cp * cy - cr * sp * sy
qy = cr * sp * cy + sr * cp * sy
qz = cr * cp * sy - sr * sp * cy
qw = cr * cp * cy + sr * sp * sy

request = f"""
pose: {{
    position: {{
        x: {args.x},
        y: {args.y},
        z: {args.z}
    }},
    orientation: {{
        x: {qx},
        y: {qy},
        z: {qz},
        w: {qw}
    }}
}},
"""

subprocess.run([
    "gz", "service",
    "-s", "/gui/move_to/pose",
    "--reqtype", "gz.msgs.GUICamera",
    "--reptype", "gz.msgs.Boolean",
    "--timeout", "5000",
    "--req", request
], check=True)
