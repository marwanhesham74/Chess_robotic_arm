"""Planar inverse kinematics for the calibrated dual-SCARA workcell."""

import math
import os
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory
from scipy.optimize import least_squares

from chess_motion_interface.geometry import Geometry
from chess_motion_interface.model import Model

J1 = 0.125579
LIM = math.pi / 2  # Home reference
J2_LIMIT = math.radians(145)
J3_LIMIT = math.radians(155)



def load() -> tuple[Model, Geometry]:
    """Load the installed workcell geometry and mock-hardware kinematic model."""
    workcell = Path(get_package_share_directory('chess_workcell_description'))
    default_profile = workcell / 'config' / 'workcell_bench_preview.yaml'
    profile = Path(os.environ.get('SCARA_GEOMETRY_FILE', str(default_profile)))
    description = Path(get_package_share_directory('dual_chess_description'))
    document = xacro.process_file(
        str(description / 'urdf' / 'dual_chess.urdf.xacro'),
        mappings={
            'geometry_file': str(profile),
            'hardware_mode': 'mock',
            'include_board': 'true',
        },
    )
    return Model(ET.fromstring(document.toxml())), Geometry.load(profile)


def tcp(model: Model, arm: str, angles: Sequence[float]) -> np.ndarray:
    """Return the world-frame front-shaft position in metres at the reference Z.

    The rotary angles are J2 and J3, in radians. J1 is the reference vertical
    joint displacement in metres.
    """
    joint_names = [arm + '_joint1', arm + '_joint2', arm + '_joint3']
    joint_positions = dict(zip(joint_names, [J1, *angles]))
    return model.fk(arm + '_front_shaft', joint_positions)


# Adaptive Cartesian Calibration
CALIBRATION_OFFSET = np.array([
    0.005930874779491072,
   -0.010818507021032778
])

CALIBRATION_SHOULDER = np.array([
    -0.2099,
    -0.0031
])

CALIBRATION_MAX_REACH = 0.359


def ik_base(m, a, xy):
    """Apply board-region compensation and solve bounded planar IK."""

    xy = np.asarray(xy, dtype=float).copy()

    abc8 = (
        a == 'robot1'
        and abs(xy[0] - 0.1225) < 1e-6
        and any(abs(xy[1] - y) < 1e-6
                for y in [0.1225, 0.0875, 0.0525])
    )

    # Rank 8 additional calibration
    rank8 = (
        a == 'robot1'
        and abs(xy[0] - 0.1225) < 1e-6
    )

    # Robot1 adaptive calibration
    if a == 'robot1' and not rank8:

        reference = np.array([0.1225, 0.1225])

        scale = 1.0

        corrected = xy + CALIBRATION_OFFSET

        # Preserve A8 calibration
        if np.linalg.norm(xy - reference) > 1e-6:

            while (
                np.linalg.norm(
                    corrected - CALIBRATION_SHOULDER
                ) > CALIBRATION_MAX_REACH
                and scale > 0
            ):

                scale = max(0.0, scale - 0.01)

                corrected = (
                    xy + CALIBRATION_OFFSET * scale
                )

        xy = corrected

    out = []

    upper = np.array([J2_LIMIT, J3_LIMIT])
    lower = -upper

    for x in np.linspace(lower[0], upper[0], 5):

        for y in np.linspace(lower[1], upper[1], 5):

            r = least_squares(
                lambda q: tcp(m, a, q)[:2] - xy,
                [x, y],
                bounds=(lower, upper),
                gtol=1e-10,
                ftol=1e-10,
                xtol=1e-10,
                max_nfev=150
            )

            if np.linalg.norm(r.fun) < 1e-5:

                if all(
                    np.linalg.norm(r.x-z) > 1e-4
                    for z in out
                ):

                    out.append(r.x)

    # Additional left correction for A8-H8 only
    if rank8:
        corrected = []

        for q in out:
            q = q.copy()
            q[0] -= np.deg2rad(2.0)
            if abc8:
                q[0] += np.deg2rad(3.0)
            q[1] -= np.deg2rad(4.0)

            if np.all(q >= lower) and np.all(q <= upper):
                corrected.append(q)

        return corrected

    if abc8:
        corrected = []

        for q in out:
            q = q.copy()
            q[0] += np.deg2rad(3.0)

            if np.all(q >= lower) and np.all(q <= upper):
                corrected.append(q)

        return corrected

    return out



# Calibration using neighboring squares
def ik_before_f8(m, a, xy):
    """Transfer board-relative displacement from the first calibrated reference."""

    xy = np.asarray(xy, dtype=float)

    references = [
        ([0.0875, 0.1225], [0.0525, 0.1225]),
        ([0.1225, 0.1225], [0.0525, 0.1225]),
        ([0.1225, 0.0875], [0.0875, 0.0875]),
        ([0.1225, 0.0525], [0.0875, 0.0525]),
    ]

    if a != 'robot1':
        return ik_base(m, a, xy)

    reference = None

    for target, ref in references:
        if np.linalg.norm(xy - target) < 1e-6:
            reference = np.array(ref)
            break

    if reference is None:
        return ik_base(m, a, xy)

    out = []
    upper = np.array([J2_LIMIT, J3_LIMIT])
    lower = -upper

    for q in ik_base(m, a, reference):

        ref_tcp = np.asarray(tcp(m, a, q)[:2])
        target = ref_tcp + (xy - reference)

        result = least_squares(
            lambda z: tcp(m, a, z)[:2] - target,
            q,
            bounds=(lower, upper),
            gtol=1e-10,
            ftol=1e-10,
            xtol=1e-10,
            max_nfev=300
        )

        if np.linalg.norm(result.fun) < 1e-5:
            if all(np.linalg.norm(result.x-z) > 1e-4
                   for z in out):
                out.append(result.x)

    return out



# F8 reference: E8 through A8 ONLY
def ik_original(m, a, xy):
    """Transfer selected rank-eight targets from the F8 reference solution."""

    xy = np.asarray(xy, dtype=float)

    selected = (
        a == 'robot1'
        and abs(xy[0] - 0.1225) < 1e-6
        and any(abs(xy[1] - y) < 1e-6 for y in [
            -0.0175, 0.0175, 0.0525,
             0.0875, 0.1225
        ])
    )

    if not selected:
        return ik_before_f8(m, a, xy)

    reference = np.array([0.1225, -0.0525])

    out = []
    upper = np.array([J2_LIMIT, J3_LIMIT])
    lower = -upper

    for q in ik_before_f8(m, a, reference):

        ref_tcp = np.asarray(tcp(m, a, q)[:2])
        target = ref_tcp + (xy - reference)

        result = least_squares(
            lambda z: tcp(m, a, z)[:2] - target,
            q,
            bounds=(lower, upper),
            gtol=1e-10,
            ftol=1e-10,
            xtol=1e-10,
            max_nfev=300
        )

        if np.linalg.norm(result.fun) < 1e-5:
            if all(np.linalg.norm(result.x-z) > 1e-4
                   for z in out):
                out.append(result.x)

    return out



# Additional XY compensation (metres)
XY_OFFSETS = {
    'robot1': np.array([-0.010, 0.025]),
    'robot2': np.array([-0.010, 0.005]),
}

def raw_ik(m, a, xy):
    """Return distinct bounded J2/J3 solutions for world XY in metres."""

    xy = np.asarray(xy, dtype=float)

    lower = np.array([-J2_LIMIT, -J3_LIMIT])
    upper = -lower

    solutions = []

    for x in np.linspace(lower[0], upper[0], 5):
        for y in np.linspace(lower[1], upper[1], 5):

            result = least_squares(
                lambda q: tcp(m, a, q)[:2] - xy,
                [x, y],
                bounds=(lower, upper),
                gtol=1e-10,
                ftol=1e-10,
                xtol=1e-10,
                max_nfev=300
            )

            if np.linalg.norm(result.fun) < 1e-5:

                if all(
                    np.linalg.norm(result.x-q) > 1e-4
                    for q in solutions
                ):
                    solutions.append(result.x)

    return solutions


def ik(m, a, xy):
    """Resolve calibrated J2/J3 candidates in radians for a world XY target."""

    mode = os.environ.get(
        "SCARA_IK_MODE", "CALIBRATED"
    ).upper()

    if mode not in ("RAW", "CALIBRATED"):
        raise ValueError("Invalid IK mode")

    if mode == "RAW":

        if os.environ.get(
            "SCARA_BRIDGE_MODE", "DRY_RUN"
        ).upper() == "HARDWARE":

            if os.environ.get(
                "SCARA_ALLOW_RAW_HARDWARE", "0"
            ) != "1":
                raise RuntimeError(
                    "RAW hardware requires explicit opt-in"
                )

            print(
                f"WARNING: {a} using uncalibrated RAW IK",
                flush=True
            )

        solutions = raw_ik(m, a, xy)

        print(
            f"{a} RAW IK: {len(solutions)} solutions",
            flush=True
        )

        return solutions


    original_solutions = ik_original(m, a, xy)
    offset = XY_OFFSETS[a].copy()

    # Adaptive calibration for unreachable squares.
    # World XY coordinates in metres.
    adaptive_offsets = {
        'robot1': [
            ([-0.1225, -0.0175], 0.50),
        ],
        'robot2': [
            ([-0.1225, 0.1225], 0.75),
            ([-0.1225, -0.1225], 0.80),
        ],
    }

    for target_xy, scale in adaptive_offsets.get(a, []):

        if np.linalg.norm(
            np.asarray(xy) - np.asarray(target_xy)
        ) < 1e-6:

            offset *= scale

            print(
                f"ADAPTIVE CALIBRATION: "
                f"{a} | scale={scale*100:.0f}%",
                flush=True
            )

            break

    # ROBOT1_FORWARD_AND_SIDE_CALIBRATION
    if a == "robot1":

        forward = 0.0135

        # Preserve A8 reachability compensation
        if np.linalg.norm(
            np.asarray(xy) - np.array([0.1225, 0.1225])
        ) < 1e-6:
            forward = 0.012

        offset[0] += forward
        offset[1] -= 0.010

        print(
            f"ROBOT1 CALIBRATION: X=+{forward*1000:.1f} mm | Y=-10 mm",
            flush=True
        )

    # ROBOT2_BACKWARD_AND_LEFT_CALIBRATION
    elif a == "robot2":

        offset[0] += 0.00875
        offset[1] -= 0.00765

        print(
            "ROBOT2 CALIBRATION: X=+8.75 mm | Y=-7.65 mm",
            flush=True
        )

    solutions = []

    lower = np.array([-J2_LIMIT, -J3_LIMIT])
    upper = np.array([J2_LIMIT, J3_LIMIT])

    for q in original_solutions:

        original_tcp = np.asarray(tcp(m, a, q)[:2])
        corrected_tcp = original_tcp + offset

        result = least_squares(
            lambda angles: tcp(m, a, angles)[:2] - corrected_tcp,
            q,
            bounds=(lower, upper),
            gtol=1e-10,
            ftol=1e-10,
            xtol=1e-10,
            max_nfev=300
        )

        if np.linalg.norm(result.fun) < 1e-5:
            solutions.append(result.x)

    print(
        f"{a} OFFSET: X={offset[0]*1000:+.1f} mm, "
        f"Y={offset[1]*1000:+.1f} mm",
        flush=True
    )

    return solutions
