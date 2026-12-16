from .ros_executor import executor_for
import os
"""Collision-checked planar SCARA commands; XY is world-frame metres, joints are degrees."""
import argparse, json, math, time, xml.etree.ElementTree as ET
import threading
import uuid
import copy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
import xacro, rclpy
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.action import ExecuteTrajectory
from sensor_msgs.msg import JointState
from chess_motion_interface.geometry import Geometry
from chess_motion_interface.model import Model
J1 = 0.125579
LIM = math.pi / 2  # Home reference
J2_LIMIT = math.radians(145)
J3_LIMIT = math.radians(155)
def load():
 p=Path(os.environ.get('SCARA_GEOMETRY_FILE', str(Path(get_package_share_directory('chess_workcell_description'))/'config/workcell_bench_preview.yaml')));d=Path(get_package_share_directory('dual_chess_description'))/'urdf/dual_chess.urdf.xacro';return Model(ET.fromstring(xacro.process_file(str(d),mappings={'geometry_file':str(p),'hardware_mode':'mock','include_board':'true'}).toxml())),Geometry.load(p)
def tcp(m,a,q):return m.fk(a+'_front_shaft',dict(zip([a+'_joint1',a+'_joint2',a+'_joint3'],[J1,*q])))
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

    mode = os.environ.get(
        "SCARA_IK_MODE", "CALIBRATED"
    ).upper()

    if mode not in ("RAW", "CALIBRATED"):
        raise ValueError("Invalid IK mode")

    if mode == "RAW":

        if os.environ.get(
            "SCARA_BRIDGE_MODE", "DRY_RUN"
        ).upper() == "HARDWARE":
            raise RuntimeError(
                "RAW IK is restricted to simulation"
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


def wait(n,f,t=20):
 rclpy.spin_until_future_complete(n,f,timeout_sec=t, executor=executor_for(n))
 if not f.done():raise RuntimeError('ROS timeout')
 return f.result()
def duration(d):return d.sec+d.nanosec*1e-9
def check_cancel(cancelled):
    if cancelled[0]:
        raise InterruptedError("Execution cancelled")


def wait_status(n, statuses, token, wanted, cancelled, timeout):
    deadline = time.monotonic() + timeout

    while time.monotonic() < deadline:
        check_cancel(cancelled)

        status = statuses.get(token, {})
        state = status.get("state")

        if state in ("FAILED", "REJECTED"):
            raise RuntimeError(status.get("detail") or state)

        if state in wanted:
            return status

        rclpy.spin_once(n, timeout_sec=0.02, executor=executor_for(n))

    raise TimeoutError(f"Hardware status timeout: {wanted}")



def hardware_preflight(traj, current):
    jt = traj.joint_trajectory
    names = list(jt.joint_names)

    if len(names) != 2 or set(names) != {
        'robot1_joint2', 'robot1_joint3'
    }:
        raise ValueError('Invalid joint names')

    def steps(a):
        v = a * 2560.0 / 360.0
        return int(math.copysign(
            math.floor(abs(v) + 0.5), v
        ))

    previous = (
        steps(math.degrees(current[0]) - 90),
        steps(math.degrees(current[1]))
    )

    previous_ns = 0
    previous_ms = 0
    count = 0

    for i, point in enumerate(jt.points):

        if len(point.positions) != 2:
            raise ValueError('Invalid positions')

        j2 = math.degrees(point.positions[
            names.index('robot1_joint2')])
        j3 = math.degrees(point.positions[
            names.index('robot1_joint3')])

        if not (
            -145.000001 <= j2 <= 145.000001
            and -155.000001 <= j3 <= 155.000001
        ):
            raise ValueError('Joint limits exceeded')

        j2 = min(145.0, max(-145.0, j2)) - 90
        j3 = min(155.0, max(-155.0, j3))

        target = (steps(j2), steps(j3))

        sec = point.time_from_start.sec
        ns = point.time_from_start.nanosec

        if sec < 0 or not 0 <= ns < 1000000000:
            raise ValueError('Invalid timestamp')

        t_ns = sec * 1000000000 + ns

        distance = max(
            abs(target[0] - previous[0]),
            abs(target[1] - previous[1])
        )

        if i == 0:
            if t_ns != 0 or distance > 1:
                raise ValueError('Invalid initial state')
            continue

        if t_ns <= previous_ns:
            raise ValueError('Non-increasing timestamp')

        t_ms = max(
            (t_ns + 500000) // 1000000,
            previous_ms + 1
        )

        dt = (t_ms - previous_ms) / 1000.0

        if not 0 < dt <= 60:
            raise ValueError('Invalid duration')

        if distance / dt > 300:
            raise ValueError(
                f'Segment {i}: step rate {distance/dt:.1f} > 300'
            )

        previous = target
        previous_ns = t_ns
        previous_ms = t_ms
        count += 1

    if not 1 <= count <= 128:
        raise ValueError(f'Invalid buffer size: {count}')

    return count



def make_final_angle_motion(n, traj, snapshot, cancelled):
    from trajectory_msgs.msg import JointTrajectoryPoint
    from moveit_msgs.srv import GetStateValidity

    original = traj.joint_trajectory
    names = list(original.joint_names)

    if set(names) != {"robot1_joint2", "robot1_joint3"} or len(names) != 2:
        raise RuntimeError("Invalid direct motion joints")

    start = np.array(original.points[0].positions)
    goal = np.array(original.points[-1].positions)
    delta = goal - start

    if not np.all(np.isfinite([start, goal])):
        raise RuntimeError("Invalid angles")

    indices = {name: snapshot.name.index(name) for name in names}

    measured = np.array([
        snapshot.position[indices[name]] for name in names
    ])

    if np.max(np.abs(start - measured)) > np.deg2rad(360.0 / 2560.0):
        raise RuntimeError("Direct motion start mismatch")

    # Check the new direct joint-space path
    validity = n.create_client(
        GetStateValidity, "/check_state_validity"
    )

    if not validity.wait_for_service(timeout_sec=5):
        raise RuntimeError("Collision checker unavailable")

    samples = max(
        1,
        int(np.ceil(np.max(np.abs(np.rad2deg(delta))) / 0.25))
    )

    for u in np.linspace(0, 1, samples + 1):
        check_cancel(cancelled)

        angles = start + delta * u

        req = GetStateValidity.Request()
        req.group_name = "robot1_planar"
        req.robot_state.joint_state = copy.deepcopy(snapshot)

        positions = list(snapshot.position)

        for name, angle in zip(names, angles):
            positions[indices[name]] = float(angle)

        req.robot_state.joint_state.position = positions

        response = wait(n, validity.call_async(req), 5)

        if not response.valid:
            raise RuntimeError(
                f"Direct path collision at {u * 100:.1f}%"
            )


    # Single synchronized point-to-point motion
    distance = float(np.max(np.abs(np.rad2deg(delta))))

    vmax = 25.0

    T = max(0.5, distance / vmax)
    total_ms = int(math.ceil(T * 1000))

    motion = JointTrajectory()
    motion.joint_names = names

    # Initial position for synchronization check
    initial = JointTrajectoryPoint()
    initial.positions = list(map(float, start))
    motion.points.append(initial)

    # One final target only
    final = JointTrajectoryPoint()
    final.positions = list(map(float, goal))

    final.time_from_start.sec = total_ms // 1000
    final.time_from_start.nanosec = (
        total_ms % 1000
    ) * 1000000

    motion.points.append(final)

    print("DIRECT PATH CHECK: PASS", flush=True)
    print("FINAL ANGLES:", np.rad2deg(goal), flush=True)
    print("HARDWARE SEGMENTS: 1", flush=True)
    print("MAX SPEED: 25 deg/s", flush=True)
    print("DURATION:", total_ms / 1000, flush=True)

    return motion



def gripper_command(node, command):

    client = node.create_client(
        Trigger, '/arduino/gripper_' + command
    )

    if not client.wait_for_service(timeout_sec=5):
        raise RuntimeError('Gripper service unavailable')

    result = wait(
        node,
        client.call_async(Trigger.Request()),
        8
    )

    if not result.success:
        raise RuntimeError(result.message)

    return result.message

def run(arm,candidates,execute,output,target_xy=None,piece=None,return_home=False,external_node=None,compact=False,z_cycle=False,surface_offset=0.0):
 owns_node = external_node is None
 if owns_node:
  rclpy.init()
 n = rclpy.create_node('planar_cli') if owns_node else external_node
 existing_subscriptions = list(n.subscriptions)
 existing_publishers = list(n.publishers)
 existing_clients = list(n.clients)
 states=[]
 n.create_subscription(JointState,'/joint_states',lambda x:states.append(x),10)
 tf=Buffer()
 listener=TransformListener(tf,n)
 cancelled=[False]
 statuses={}
 hw_requested=False
 complete=False
 h=None
 stop_client=None
 ac=None

 def status_cb(msg):
  try:
   status=json.loads(msg.data)
   statuses[status['id']]=status
  except (ValueError, KeyError, TypeError):
   pass

 def cancel_cb(msg):
  cancelled[0]=True

 n.create_subscription(
     String,f'/{arm}/execution_status',status_cb,10
 )
 n.create_subscription(
     String,'/planar/cancel_execution',cancel_cb,10
 )
 try:
  deadline=time.monotonic()+10
  while not states and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1, executor=executor_for(n))
  if not states:raise RuntimeError('No joint state; launch planar.launch.py first')
  names={x:i for i,x in enumerate(states[-1].name)};other='robot2'if arm=='robot1'else'robot1'
  gripper_before = None
  pick_place_hardware = False

  snapshot = copy.deepcopy(states[-1])
  planning_snapshot = copy.deepcopy(snapshot)
  names = {x:i for i,x in enumerate(snapshot.name)}

  for robot in ('robot1', 'robot2'):
   if abs(snapshot.position[names[robot+'_joint1']] - J1) > 1e-4:
    raise RuntimeError('XY ONLY: both J1 axes must be fixed at HOME')

  hardware = (
      execute and
      os.environ.get('SCARA_BRIDGE_MODE','DRY_RUN').upper() == 'HARDWARE'
  )

  target = J1
  if hardware and abs(surface_offset) > 1e-9:
   raise RuntimeError('Non-board Z targets require physical bin commissioning')

  if z_cycle:
   if arm not in ('robot1', 'robot2') or return_home:
    raise RuntimeError('Invalid Robot2 Z cycle')

   if hardware and os.environ.get('SCARA_ENABLE_BOTH_Z') != '1':
    raise RuntimeError('Hardware Z is not enabled')

   from .vertical_ik import piece_descent

   descent = piece_descent(piece) - surface_offset
   if not math.isfinite(descent) or not 0 < descent <= 0.095183334:
    raise ValueError("Z outside calibrated travel")

   print(
       f"Z: {piece} | DOWN {descent*1000:.3f} mm "
       f"| HOLD 2.0 s | UP",
       flush=True
   )

  from .combined_motion import (
      build_motion, PathBlocked, confirm_state,
      simulate, bridge_ready, replay, NAMES, configure_arm
  )

  configure_arm(arm)

  combined = None
  client=n.create_client(GetMotionPlan,'/plan_kinematic_path')
  if not client.wait_for_service(timeout_sec=10):raise RuntimeError('MoveIt planner unavailable')
  chosen=None
  current = np.array([
      snapshot.position[names[arm+'_joint2']],
      snapshot.position[names[arm+'_joint3']]
  ])
  candidates = sorted(
      candidates,
      key=lambda q: np.linalg.norm(np.asarray(q)-current)
  )
  if (
      os.environ.get("SCARA_STRICT_FINAL_ANGLE", "0") == "1"
      and not hardware
  ):

      from moveit_msgs.msg import RobotTrajectory
      from trajectory_msgs.msg import JointTrajectoryPoint

      for q_direct in candidates:

          check_cancel(cancelled)

          print(
              f"DIRECT IK {arm}: "
              f"{np.degrees(q_direct)}",
              flush=True
          )

          direct = RobotTrajectory()

          direct.joint_trajectory.joint_names = [
              arm + "_joint2",
              arm + "_joint3"
          ]

          first = JointTrajectoryPoint()
          first.positions = list(map(float, current))

          last = JointTrajectoryPoint()
          last.positions = list(map(float, q_direct))

          direct.joint_trajectory.points = [
              first, last
          ]

          try:

              combined = build_motion(
                  n,
                  snapshot,
                  direct,
                  J1,
                  True,
                  cancelled, z_cycle=z_cycle, piece=piece, surface_offset=surface_offset
              )

              if len(combined.points) > (5 if z_cycle else 2):
                  raise PathBlocked(
                      "Expected one direct segment"
                  )

              chosen = (q_direct, direct)

              print(
                  "DIRECT IK PATH ACCEPTED",
                  flush=True
              )

              break

          except PathBlocked as exc:

              print(
                  f"DIRECT IK REJECTED: {exc}",
                  flush=True
              )

      if chosen is None:
          raise RuntimeError(
              "All direct IK paths are blocked"
          )

  for q in ([] if chosen is not None else candidates):
   check_cancel(cancelled)
   req=GetMotionPlan.Request();r=req.motion_plan_request;r.group_name=arm+'_planar';r.pipeline_id='ompl';r.planner_id='RRTConnectkConfigDefault';r.allowed_planning_time=8.;r.num_planning_attempts=3;r.max_velocity_scaling_factor=math.radians(22.0);r.max_acceleration_scaling_factor=.25;r.start_state.joint_state=planning_snapshot
   c=Constraints()
   for i,v in enumerate(q,2):c.joint_constraints.append(JointConstraint(joint_name=f'{arm}_joint{i}',position=float(v),tolerance_above=1e-4,tolerance_below=1e-4,weight=1.))
   r.goal_constraints=[c]
   planners=[('pilz_industrial_motion_planner','PTP'),('ompl','RRTConnectkConfigDefault')] if os.environ.get('SCARA_SMOOTH_PLANNING','1')!='0' else [('ompl','RRTConnectkConfigDefault')]
   for pipeline,planner in planners:
    r.pipeline_id=pipeline;r.planner_id=planner
    res=wait(n,client.call_async(req)).motion_plan_response
    if res.error_code.val==1 and res.trajectory.joint_trajectory.points:
     if arm in ('robot1', 'robot2'):
      try:
       combined = build_motion(n, snapshot, res.trajectory, target,
                               os.environ.get('SCARA_FINAL_ANGLE','1') == '1', cancelled, z_cycle=z_cycle, piece=piece, surface_offset=surface_offset)
      except PathBlocked as exc:
       print(f'COMBINED ROUTE REJECTED: {exc}', flush=True)
       continue
     chosen = (q, res.trajectory)
     break
   if chosen:break
  if not chosen:raise RuntimeError('No collision-free MoveIt trajectory for any IK solution')
  q,traj=chosen;data={'arm':arm,'planning_group':arm+'_planar','goal_rad':[J1,*map(float,q)],'executed':False,'joint_names':list(traj.joint_trajectory.joint_names),'j1_commanded':any(n.endswith('_joint1') for n in traj.joint_trajectory.joint_names),'points':[{'positions':list(p.positions),'velocities':list(p.velocities),'accelerations':list(p.accelerations),'time_s':duration(p.time_from_start)}for p in traj.joint_trajectory.points]}
  bridge=None
  data['planner_pipeline'] = 'direct_ik' if os.environ.get('SCARA_STRICT_FINAL_ANGLE','0') == '1' and not hardware else r.pipeline_id;data['planner_id'] = 'FINAL_ANGLE' if os.environ.get('SCARA_STRICT_FINAL_ANGLE','0') == '1' and not hardware else r.planner_id

  if arm in ('robot1', 'robot2'):
   data.update(goal_rad=list(combined.points[-1].positions),
               joint_names=list(combined.joint_names), j1_commanded=True,
               points=[{'positions':list(p.positions), 'velocities':list(p.velocities),
                        'accelerations':list(p.accelerations), 'time_s':duration(p.time_from_start)}
                       for p in combined.points],
               hardware_segments=len(combined.points)-1,
               z_descent_mm=(J1-target)*1000)
  if combined is not None:
      start_angles = np.degrees(combined.points[0].positions[1:])
      final_angles = np.degrees(combined.points[-1].positions[1:])
      delta = final_angles - start_angles
      motor = final_angles - np.array([90.0, 0.0])

      print(f"===== {arm.upper()} MOTION =====", flush=True)
      print("START J2/J3:", start_angles, flush=True)
      print("FINAL J2/J3:", final_angles, flush=True)
      print("DELTA J2/J3:", delta, flush=True)
      print("MOTOR X/Y TARGET DEG:", motor, flush=True)
      print("SEGMENTS:", len(combined.points)-1, flush=True)

  if execute:
   check_cancel(cancelled)
   ac = ActionClient(n, ExecuteTrajectory, '/execute_trajectory')
   if not ac.wait_for_server(timeout_sec=10):
    raise RuntimeError('MoveIt execution unavailable')
   if arm in ('robot1', 'robot2'):
    from moveit_msgs.msg import RobotTrajectory
    motion = RobotTrajectory()
    motion.joint_trajectory = combined
    active_names = NAMES
    initial = list(combined.points[0].positions)
    final = list(combined.points[-1].positions)
    if hardware:
     prepare_pub = n.create_publisher(JointTrajectory, f'/{arm}/prepare_trajectory', 10)
     start_pub = n.create_publisher(String, f'/{arm}/start_trajectory', 10)
     stop_client = n.create_client(Trigger, f'/{arm}/arduino/stop')
     if not stop_client.wait_for_service(timeout_sec=5):
      raise RuntimeError('Arduino STOP unavailable')
     deadline = time.monotonic()+5
     while prepare_pub.get_subscription_count()==0 or start_pub.get_subscription_count()==0:
      check_cancel(cancelled)
      if time.monotonic() >= deadline:
       raise RuntimeError('Arduino bridge unavailable')
      rclpy.spin_once(n, timeout_sec=.05, executor=executor_for(n))
     bridge_ready(n, initial, cancelled)
     if pick_place_hardware and gripper_command(n, 'status') != gripper_before:
      raise RuntimeError('Gripper state changed during planning')
    # Check both arms still match the original snapshot before executing.
    all_names = [f'robot{a}_joint{i}' for a in (1,2) for i in (1,2,3)]
    confirm_state(n, states, [snapshot.position[snapshot.name.index(x)] for x in all_names],
                  cancelled, names=all_names)
    hw_requested = hardware
    print('XY SIMULATION START', flush=True)
    if len(combined.points)>1:
     simulate(n, ac, motion, cancelled)
    confirm_state(n, states, final, cancelled, names=active_names)
    confirm_state(n, states, [target, *map(float,q)], cancelled, names=active_names)
    print('XY SIMULATION DONE', flush=True)
    if hardware:
     # The real arm is still at the initial state. Nothing was buffered or run yet.
     bridge_ready(n, initial, cancelled)
     if pick_place_hardware and gripper_command(n, 'status') != gripper_before:
      raise RuntimeError('Gripper state changed during simulation')
     if len(combined.points)>1:
      replay(n, combined, prepare_pub, start_pub, statuses, cancelled)
     data['hardware_mode_dispatched'] = 'XY simulation first, then one hardware buffer'
     if pick_place_hardware:
      check_cancel(cancelled)
      command = 'close' if gripper_before == 'OPEN' else 'open'
      gripper_command(n, command)
      print('PICK DONE - GRIPPER CLOSED' if command == 'close' else
            'PLACE DONE - GRIPPER OPEN', flush=True)
     data['hardware_done'] = True
     print('SIMULATION DONE + HARDWARE DONE', flush=True)
   else:
    simulate(n, ac, traj, cancelled)
   active_names = [arm+f'_joint{i}' for i in (1,2,3)]
   expected = [J1, *map(float,q)]
   confirm_state(n, states, expected, cancelled, names=active_names)
   lookup = dict(zip(states[-1].name,states[-1].position))
   actual = [lookup[x] for x in active_names]
   data.update(executed=True, actual_final_rad=actual)
   if target_xy is not None:
    end=time.monotonic()+2
    while time.monotonic()<end:
     rclpy.spin_once(n,timeout_sec=.05, executor=executor_for(n))
     try:
      t=tf.lookup_transform('world',arm+'_front_shaft',rclpy.time.Time());live=np.array([t.transform.translation.x,t.transform.translation.y]);break
     except Exception: pass
    else: raise RuntimeError('Live TCP TF unavailable')
    data['live_tcp_world_xy_m']=live.tolist();data['live_tcp_xy_error_mm']=float(np.linalg.norm(live-np.asarray(target_xy))*1000.)
   complete=True
  if output:
   data['joint_state_samples']=[{'time_s':duration(x.header.stamp),'names':list(x.name),'positions':list(x.position),'velocities':list(x.velocity)} for x in states]
   Path(output).parent.mkdir(parents=True,exist_ok=True);Path(output).write_text(json.dumps(data,indent=2)+'\n')
  if compact:
   print(json.dumps({
       'arm': data['arm'],
       'executed': data['executed'],
       'planner': data.get('planner_id'),
       'actual_final_rad': data.get('actual_final_rad'),
       'hardware_done': data.get('hardware_done', False),
       'live_tcp_xy_error_mm': data.get('live_tcp_xy_error_mm')
   }), flush=True)
  else:
   print(json.dumps(data,indent=2))
  return data
 finally:
  if not complete and rclpy.ok():

   if hw_requested and stop_client is not None:
    try:
     response=wait(
         n,stop_client.call_async(Trigger.Request()),7
     )
     if not response.success:
      print("WARNING: Arduino STOP not confirmed")
    except Exception as e:
     print(f"WARNING: Arduino STOP failed: {e}")

   if h is not None and h.accepted:
    try:
     wait(n,h.cancel_goal_async(),5)
    except Exception as e:
     print(f"WARNING: MoveIt cancellation failed: {e}")

  if ac is not None:
   ac.destroy()
  for sub in list(n.subscriptions):
   if sub not in existing_subscriptions:
    n.destroy_subscription(sub)
  for pub in list(n.publishers):
   if pub not in existing_publishers:
    n.destroy_publisher(pub)
  for client in list(n.clients):
   if client not in existing_clients:
    n.destroy_client(client)
  if owns_node:
   n.destroy_node()
   if rclpy.ok():
    rclpy.shutdown()
def main():
 p=argparse.ArgumentParser();p.add_argument('--arm',choices=['robot1','robot2'],default='robot1');p.add_argument('--execute',action='store_true');p.add_argument('--output');s=p.add_subparsers(dest='mode',required=True);j=s.add_parser('joint');j.add_argument('--j2',type=float,required=True);j.add_argument('--j3',type=float,required=True);xy=s.add_parser('xy');xy.add_argument('--x',type=float,required=True);xy.add_argument('--y',type=float,required=True);sq=s.add_parser('square');sq.add_argument('square');sq.add_argument('--piece',choices=['pawn','knight','rook','bishop','king','queen']);s.add_parser('home');a=p.parse_args();m,g=load()
 target=None
 if a.mode=='joint':
  q = np.radians([a.j2,a.j3])
  if not np.all(np.isfinite(q)) or abs(q[0]) > J2_LIMIT or abs(q[1]) > J3_LIMIT:
   print('ERROR: Joint target outside limits')
   return 1
  qs=[q]
 elif a.mode=='home':qs=[np.array([LIM,0.])]
 elif a.mode=='xy':target=np.array([a.x,a.y]);qs=ik(m,a.arm,target)
 else:target=g.square(a.square,0)[:2];qs=ik(m,a.arm,target)
 if not qs: print('ERROR: target is outside fixed-height horizontal joint limits'); return 1
 try: run(a.arm,qs,a.execute,a.output,target,getattr(a,'piece',None),a.mode=='home')
 except Exception as e: print(f'ERROR: {e}'); return 1
 return 0
