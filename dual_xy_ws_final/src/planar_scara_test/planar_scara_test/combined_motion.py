from .vertical_ik import piece_descent, Z_HOLD_SECONDS
from .ros_executor import executor_for
import os
"""Build, validate and execute a complete robot1 XYZ route."""
import copy
import math
import time
import uuid
import json
import numpy as np
import rclpy
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.action import ExecuteTrajectory
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = 'robot1'
NAMES = ['robot1_joint1', 'robot1_joint2', 'robot1_joint3']

def configure_arm(arm):
    global ARM
    if arm not in ('robot1', 'robot2'):
        raise ValueError('Invalid robot')
    ARM = arm
    NAMES[:] = [f'{arm}_joint{i}' for i in (1, 2, 3)]

Z_HOME = 0.125579
Z_MIN = Z_HOME - 0.095183334

class PathBlocked(RuntimeError):
    pass


def xyz(snapshot):
    lookup = dict(zip(snapshot.name, snapshot.position))
    return np.array([lookup[name] for name in NAMES], dtype=float)


def xy_steps(angle):
    value = angle * 2560.0 / 360.0
    return int(math.copysign(math.floor(abs(value) + 0.5), value))


def steps(point, allow_z=False):
    z, j2, j3 = point
    if not np.all(np.isfinite(point)):
        raise ValueError('Nonfinite XYZ')
    if allow_z and ARM in ('robot1', 'robot2'):
        if not Z_HOME - 0.095183334 <= z <= Z_HOME + 1e-9:
            raise ValueError('Z outside working limits')
    elif abs(z - Z_HOME) > 0.0001:
        raise ValueError('Z outside working limits')
    a, b = math.degrees(j2), math.degrees(j3)
    if not (-145.000001 <= a <= 145.000001 and -155.000001 <= b <= 155.000001):
        raise ValueError('Model joint limits exceeded')
    p = (xy_steps(min(145., max(-145., a)) - 90.),
         xy_steps(min(155., max(-155., b))),
         round((z - Z_HOME) * 8000.))
    if not -761 <= p[2] <= 0:
        raise ValueError('Z outside hardware steps')
    return p


def make_trajectory(waypoints, direct=False, z_cycle=False):
    """Retiming of piecewise linear joint-space route; same targets on both sides."""
    jt = JointTrajectory()
    jt.joint_names = NAMES.copy()
    elapsed_ms = 0
    prev = np.asarray(waypoints[0], dtype=float)
    prev_steps = steps(prev, allow_z=z_cycle)
    first = JointTrajectoryPoint()
    first.positions = prev.tolist()
    jt.points.append(first)
    for point in waypoints[1:]:
        point = np.asarray(point, dtype=float)
        same = np.max(np.abs(point - prev)) < 1e-9

        hold = (
            z_cycle and same
            and point[0] < Z_HOME - 1e-6
        )

        if same and not hold:
            continue

        new_steps = steps(point, allow_z=z_cycle)
        dz = abs(point[0] - prev[0])
        dxy = float(np.max(np.abs(np.rad2deg(point[1:] - prev[1:]))))
        if dz > 1e-9 and dxy > 1e-7:
            raise ValueError('Unsafe combined Z and XY segment')
        if dxy > 1e-7 and (abs(prev[0]-Z_HOME) > 1e-9 or abs(point[0]-Z_HOME) > 1e-9):
            raise ValueError('Raise Z before XY motion')
        if new_steps[:2] != prev_steps[:2] and (new_steps[2] != 0 or prev_steps[2] != 0):
            raise ValueError('Raise Z before XY motion (hardware)')
        dxy_steps = max(abs(new_steps[i]-prev_steps[i]) for i in (0, 1))
        dz_steps = abs(new_steps[2]-prev_steps[2])
        dt = max(0.5 if direct or dz > 1e-9 else 0.1,
                 dz/0.010, dxy/25.0, dxy_steps/300.0, dz_steps/160.0)
        if hold:
            dt = Z_HOLD_SECONDS

        dt_ms = math.ceil(dt * 1000)
        if dt_ms > 60000:
            raise ValueError('Segment exceeds 60 s')
        elapsed_ms += dt_ms
        p = JointTrajectoryPoint()
        p.positions = point.tolist()
        p.time_from_start.sec = elapsed_ms // 1000
        p.time_from_start.nanosec = (elapsed_ms % 1000)*1000000
        jt.points.append(p)
        prev, prev_steps = point, new_steps
    if len(jt.points)-1 > 128:
        raise PathBlocked('Combined route exceeds 128 hardware segments')
    return jt


def build_motion(node, snapshot, planar, target_z,
                 prefer_direct, cancelled, z_cycle=False, piece=None, surface_offset=0.0):
    from .cli import wait, check_cancel
    start = xyz(snapshot)
    steps(start)
    if abs(target_z - Z_HOME) > 0.0001:
        raise ValueError('Invalid target Z')
    raised = start.copy()
    raised[0] = Z_HOME
    src = planar.joint_trajectory
    if set(src.joint_names) != set(NAMES[1:]) or not src.points:
        raise ValueError('Invalid planar trajectory')
    indices = [src.joint_names.index(n) for n in NAMES[1:]]
    xy = [np.array([p.positions[i] for i in indices], dtype=float) for p in src.points]
    if np.max(np.abs(xy[0] - start[1:])) > math.radians(360./2560.):
        raise ValueError('Plan start differs from actual XY')
    checker = node.create_client(GetStateValidity, '/check_state_validity')
    if not checker.wait_for_service(timeout_sec=5):
        raise RuntimeError('Collision checker unavailable')
    ix = [snapshot.name.index(n) for n in NAMES]

    def validate(jt):
        way = [np.array(p.positions) for p in jt.points]
        edges = list(zip(way, way[1:])) or [(way[0], way[0])]
        for a, b in edges:
            delta = np.abs(b-a)
            count = max(1, math.ceil(delta[0]/0.0005),
                        math.ceil(float(np.max(np.rad2deg(delta[1:])))/0.25))
            for u in np.linspace(0., 1., count+1):
                check_cancel(cancelled)
                req = GetStateValidity.Request()
                req.group_name = ARM
                req.robot_state.joint_state = copy.deepcopy(snapshot)
                p = list(snapshot.position)
                for i, val in zip(ix, a+(b-a)*u):
                    p[i] = float(val)
                req.robot_state.joint_state.position = p
                response = wait(
                    node, checker.call_async(req), 5
                )

                if not response.valid:

                    angles = np.degrees(
                        (a+(b-a)*u)[1:]
                    )

                    contacts = [
                        (c.contact_body_1, c.contact_body_2)
                        for c in response.contacts
                    ]

                    detail = (
                        f"ARM={ARM} | "
                        f"EDGE PROGRESS={u*100:.1f}% | "
                        f"J2/J3={angles.tolist()} | "
                        f"CONTACTS={contacts}"
                    )

                    print(
                        "COLLISION DEBUG: " + detail,
                        flush=True
                    )

                    raise PathBlocked(detail)

    def route(planar_points, direct=False):
        way = [start, raised]
        way.extend(np.array([Z_HOME, *q]) for q in planar_points)
        way.append(np.array([target_z, *xy[-1]]))
        if z_cycle:

            if ARM not in ('robot1', 'robot2'):
                raise ValueError('Invalid robot for Z cycle')

            descent = piece_descent(piece) - surface_offset
            if not math.isfinite(descent) or not 0 < descent <= Z_HOME - Z_MIN + 1e-9:
                raise ValueError("Capture placement outside calibrated Z travel")
            down = np.array([
                Z_HOME - (piece_descent(piece) - surface_offset), *xy[-1]
            ])

            up = np.array([
                Z_HOME, *xy[-1]
            ])

            way.extend([down, down.copy(), up])

        jt = make_trajectory(
            way, direct, z_cycle=z_cycle
        )
        validate(jt)
        return jt

    try:
        if prefer_direct:
            try:
                jt = route([xy[-1]], direct=True)
                print('DIRECT XYZ PATH CHECK: PASS', flush=True)
                return jt
            except PathBlocked as exc:
                print('DIRECT PATH BLOCKED; checking MoveIt waypoints:', exc, flush=True)
        if os.environ.get(
            'SCARA_STRICT_FINAL_ANGLE', '0'
        ) == '1':
            raise PathBlocked(
                'STRICT FINAL ANGLE: direct path blocked; '
                'trying another IK solution'
            )

        jt = route(xy)
        print('FALLBACK XYZ PATH CHECK: PASS', flush=True)
        return jt
    finally:
        node.destroy_client(checker)


def trajectory_seconds(jt):
    t = jt.points[-1].time_from_start
    return t.sec + t.nanosec*1e-9


def confirm_state(node, states, expected, cancelled, names=NAMES, timeout=5.):
    from .cli import check_cancel
    deadline = time.monotonic() + timeout
    # Require a new message after completion, not a stale cached sample.
    count = len(states)
    while time.monotonic() < deadline:
        check_cancel(cancelled)
        rclpy.spin_once(node, timeout_sec=0.05, executor=executor_for(node))
        if len(states) <= count:
            continue
        lookup = dict(zip(states[-1].name, states[-1].position))
        if all(n in lookup and math.isfinite(lookup[n]) and
               abs(lookup[n]-v) <= (0.0001 if n.endswith('_joint1') else 0.002)
               for n, v in zip(names, expected)):
            return
    raise RuntimeError('Simulation state mismatch: '+str(list(expected)))


def simulate(node, action, traj, cancelled):
    from .cli import wait, check_cancel
    goal = wait(node, action.send_goal_async(ExecuteTrajectory.Goal(trajectory=traj)))
    if not goal.accepted:
        raise RuntimeError('MoveIt execution rejected')
    try:
        future = goal.get_result_async()
        deadline = time.monotonic() + trajectory_seconds(traj.joint_trajectory) + 20.
        while not future.done():
            check_cancel(cancelled)
            if time.monotonic() >= deadline:
                raise TimeoutError('Simulation timeout')
            rclpy.spin_once(node, timeout_sec=0.02, executor=executor_for(node))
        check_cancel(cancelled)
        response = future.result()
        if response is None or response.result.error_code.val != 1 or response.status != 4:
            raise RuntimeError('MoveIt execution failed')
    except BaseException:
        try:
            wait(node, goal.cancel_goal_async(), 5)
        except Exception:
            pass
        raise


def bridge_ready(node, initial, cancelled):
    from .cli import wait, check_cancel
    check_cancel(cancelled)
    client = node.create_client(Trigger, f'/{ARM}/arduino/motion_status')
    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError('Arduino motion_status unavailable')
        response = wait(node, client.call_async(Trigger.Request()), 8)
        if not response.success:
            raise RuntimeError(response.message)
        info = json.loads(response.message)
        if not info['serial'] or not info['home'] or not info['enabled']:
            raise RuntimeError('SET_HOME and ENABLE required')
        if max(abs(a-b) for a,b in zip(steps(initial), info['position'])) > 1:
            raise RuntimeError('Simulation / hardware start position mismatch; re-sync required')
        print('BRIDGE READY:', 'HARDWARE' if info['serial'] else 'DRY RUN', flush=True)
        check_cancel(cancelled)
    finally:
        node.destroy_client(client)


def replay(node, jt, prepare_pub, start_pub, statuses, cancelled):
    from .cli import wait_status, check_cancel
    token = uuid.uuid4().hex
    prepared = copy.deepcopy(jt)
    prepared.header.frame_id = token
    check_cancel(cancelled)
    prepare_pub.publish(prepared)
    wait_status(node, statuses, token, {'READY'}, cancelled, 60)
    check_cancel(cancelled)
    print('HARDWARE BUFFER READY: XY ROUTE', flush=True)
    start_pub.publish(String(data=token))
    wait_status(node, statuses, token, {'DONE'}, cancelled, trajectory_seconds(jt)+25.)
    print('HARDWARE XY DONE', flush=True)
