import math
import struct
from pathlib import Path

import numpy as np


# Physical dimensions (meters)
BOARD_HEIGHT = 0.080
GRIPPER_LENGTH = 0.140
PHYSICAL_HOME_HEIGHT = 0.278
MOUNT_OFFSET = 0.052

PLATE_HOME_HEIGHT = PHYSICAL_HOME_HEIGHT - MOUNT_OFFSET

J1_MIN = 0.0
J1_MAX = 0.126

# Motor configuration (provisional)
Z_STEPS_PER_MM = 8.0

# Chess pieces height (meters)
PIECE_HEIGHT = {
    "pawn":   0.034,
    "knight": 0.046,
    "rook":   0.037,
    "bishop": 0.051,
    "king":   0.064,
    "queen":  0.057
}


def read_stl(path):
    data = Path(path).read_bytes()
    vertices = []

    count = struct.unpack_from("<I", data, 80)[0]

    if len(data) == 84 + count * 50:
        for i in range(count):
            values = struct.unpack_from(
                "<12fH", data, 84 + i * 50
            )
            vertices.extend([
                values[3:6],
                values[6:9],
                values[9:12]
            ])
    else:
        for line in data.decode().splitlines():
            parts = line.strip().split()
            if parts and parts[0] == "vertex":
                vertices.append(
                    list(map(float, parts[1:4]))
                )

    return np.asarray(vertices)


class VerticalIK:

    def __init__(self, model, mesh_path, arm="robot1"):

        self.model = model
        self.arm = arm

        joints = {
            arm + "_joint1": 0.0,
            arm + "_joint2": math.pi / 2,
            arm + "_joint3": 0.0
        }

        # Read actual CAD geometry
        vertices = read_stl(mesh_path)

        # Moving plate reference
        plate_origin = model.fk(
            arm + "_link1", joints
        )

        # Local -Y corresponds to world +Z
        self.plate_min = (
            plate_origin[2] - vertices[:, 1].max()
        )

        # Shaft height at J1 = 0
        shaft = model.fk(
            arm + "_front_shaft", joints
        )

        self.shaft_min = float(shaft[2])

        # Calculate HOME from plate height
        self.home = PLATE_HOME_HEIGHT - self.plate_min

        self.check_limits(self.home)

        self.shaft_home = self.shaft_min + self.home

        self.gripper_home = (
            self.shaft_home - GRIPPER_LENGTH
        )

    def check_limits(self, j1):

        if not math.isfinite(j1):
            raise ValueError("Invalid J1 value")

        if not J1_MIN <= j1 <= J1_MAX:
            raise ValueError(
                f"J1 outside limits: {j1*1000:.3f} mm"
            )

    def solve(self, piece, grip_depth=0.0):

        if piece not in PIECE_HEIGHT:
            raise ValueError("Unknown chess piece")

        height = PIECE_HEIGHT[piece]

        if not 0 <= grip_depth < height:
            raise ValueError("Invalid grip depth")

        # Desired gripper tip height
        target_tip = (
            BOARD_HEIGHT + height - grip_depth
        )

        # Required shaft height
        target_shaft = target_tip + GRIPPER_LENGTH

        # Calculate vertical joint
        j1 = target_shaft - self.shaft_min

        self.check_limits(j1)

        # Hardware zero is HOME
        relative_mm = (j1 - self.home) * 1000

        steps = round(
            relative_mm * Z_STEPS_PER_MM
        )

        return {
            "piece": piece,
            "j1_m": j1,
            "j1_mm": j1 * 1000,
            "hardware_z_mm": relative_mm,
            "motor_steps": steps,
            "shaft_height_mm": target_shaft * 1000,
            "tip_height_mm": target_tip * 1000
        }


TCP_HOME_M = 0.19035
GRIP_DEPTH_M = 0.018833333
MAX_Z_DESCENT_M = 0.095183334
MAX_Z_STEPS = 761
Z_HOLD_SECONDS = 2.0

def piece_descent(piece):

    symbols = {
        "p": "pawn",
        "r": "rook",
        "n": "knight",
        "b": "bishop",
        "q": "queen",
        "k": "king"
    }

    name = str(piece).strip().lower()
    name = symbols.get(name, name)

    if name not in PIECE_HEIGHT:
        raise ValueError("Unknown piece: " + name)

    descent = (
        TCP_HOME_M
        - BOARD_HEIGHT
        - PIECE_HEIGHT[name]
        + GRIP_DEPTH_M
    )

    if not 0 < descent <= MAX_Z_DESCENT_M:
        raise ValueError("Z limit exceeded")

    if not -MAX_Z_STEPS <= round(-descent*8000) < 0:
        raise ValueError("Z step limit exceeded")

    return descent
