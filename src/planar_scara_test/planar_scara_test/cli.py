"""Collision-checked SCARA planning and execution commands."""

import argparse
import json
import math
import os
import time
import threading
import uuid
import copy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory
from pathlib import Path
import numpy as np
import rclpy
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.action import ExecuteTrajectory
from sensor_msgs.msg import JointState
from .ros_executor import executor_for
from .inverse_kinematics import (
    J1,
    J2_LIMIT,
    J3_LIMIT,
    LIM,
    ik,
    load,
    raw_ik,
    tcp,
)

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



def gripper_command(node, arm, command):

    if arm not in ("robot1", "robot2"):
        raise ValueError("Invalid gripper arm")

    if command not in ("open", "close", "status"):
        raise ValueError("Invalid gripper command")

    client = node.create_client(
        Trigger, f'/{arm}/arduino/gripper_{command}'
    )

    try:
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError("Gripper service unavailable")

        result = wait(
            node,
            client.call_async(Trigger.Request()),
            8
        )

        if result is None or not result.success:
            raise RuntimeError(
                result.message if result else "No gripper response"
            )

        return result.message

    finally:
        node.destroy_client(client)


def run(arm,candidates,execute,output,target_xy=None,piece=None,return_home=False,external_node=None,compact=False,z_cycle=False,surface_offset=0.0,use_gripper=False,drop_at_bin=False):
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

  if use_gripper and (not hardware or not z_cycle):
   raise RuntimeError("Gripper requires Hardware and a valid Z cycle")

  drop_hardware = bool(hardware and drop_at_bin)

  if drop_hardware:
   if os.environ.get("SCARA_SHARED_BIN_READY") != "1":
    raise RuntimeError("Shared capture bin is not commissioned")

   if z_cycle or use_gripper or return_home:
    raise RuntimeError("Invalid shared bin drop configuration")

   if os.environ.get("SCARA_IK_MODE", "").upper() != "CALIBRATED":
    raise RuntimeError("Shared bin requires Calibrated IK")

   if gripper_command(n, arm, "status") != "CLOSED":
    raise RuntimeError("DROP requires a closed gripper")

  pick_place_hardware = bool(hardware and use_gripper and z_cycle)

  if pick_place_hardware:
   gripper_before = gripper_command(n, arm, "status")

   if gripper_before not in ("OPEN", "CLOSED", "UNKNOWN"):
    raise RuntimeError("Invalid gripper state")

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

  if arm == 'robot2':
   print(f'ROBOT2 IK CANDIDATES: {len(candidates)}', flush=True)
   for index, candidate in enumerate(candidates):
    print(f'IK {index+1}: {np.degrees(candidate)} deg', flush=True)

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
    if arm == 'robot2':
     from moveit_msgs.msg import MoveItErrorCodes
     code = res.error_code.val
     error_name = next(
      (name for name in dir(MoveItErrorCodes)
       if name.isupper()
       and getattr(MoveItErrorCodes, name) == code),
      'UNKNOWN'
     )
     print(
      f'ROBOT2 PLANNER: {pipeline}/{planner} | '
      f'IK={np.degrees(q)} | '
      f'CODE={code} ({error_name}) | '
      f'POINTS={len(res.trajectory.joint_trajectory.points)}',
      flush=True
     )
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
     if pick_place_hardware and gripper_command(n, arm, 'status') != gripper_before:
      raise RuntimeError('Gripper state changed during planning')
    # Check both arms still match the original snapshot before executing.
    all_names = [f'robot{a}_joint{i}' for a in (1,2) for i in (1,2,3)]
    confirm_state(n, states, [snapshot.position[snapshot.name.index(x)] for x in all_names],
                  cancelled, names=all_names)
    hw_requested = hardware
    if not hardware:
     print('XY SIMULATION START', flush=True)
     if len(combined.points)>1:
      simulate(n, ac, motion, cancelled)
     confirm_state(n, states, final, cancelled, names=active_names)
     confirm_state(n, states, [target, *map(float,q)], cancelled, names=active_names)
     print('XY SIMULATION DONE', flush=True)
    if hardware:
     from .combined_motion import synchronized_execute
     bridge_ready(n, initial, cancelled)
     if pick_place_hardware and gripper_command(n, arm, 'status') != gripper_before:
      raise RuntimeError('Gripper state changed before synchronized execution')
     if pick_place_hardware:

      from .combined_motion import split_gripper_cycle

      down_motion, up_motion = split_gripper_cycle(combined)

      check_cancel(cancelled)

      # UNKNOWN is allowed only for initial empty-gripper
      # commissioning. Open explicitly before the first pick.
      if gripper_before in ("UNKNOWN", "OPEN"):
       gripper_command(n, arm, "open")
       action = "close"
      else:
       action = "open"

      check_cancel(cancelled)

      print(f"{arm}: APPROACH + Z DOWN", flush=True)

      synchronized_execute(
          n, ac, down_motion, prepare_pub,
          start_pub, statuses, cancelled, stop_client
      )

      confirm_state(
          n, states,
          list(down_motion.points[-1].positions),
          cancelled, names=active_names
      )

      check_cancel(cancelled)

      print(f"{arm}: GRIPPER {action.upper()}", flush=True)

      gripper_command(n, arm, action)

      expected_gripper = (
          "CLOSED" if action == "close" else "OPEN"
      )

      if gripper_command(n, arm, "status") != expected_gripper:
       raise RuntimeError("Gripper command state mismatch")

      check_cancel(cancelled)

      print(f"{arm}: Z UP", flush=True)

      synchronized_execute(
          n, ac, up_motion, prepare_pub,
          start_pub, statuses, cancelled, stop_client
      )

      check_cancel(cancelled)

      data["gripper_state"] = expected_gripper
      data["hardware_mode_dispatched"] = "Synchronized split pick/place"

      print(
          "PICK DONE" if action == "close" else "PLACE DONE",
          flush=True
      )

     else:
      if len(combined.points)>1:
       synchronized_execute(
           n, ac, combined, prepare_pub,
           start_pub, statuses, cancelled, stop_client
       )

      data["hardware_mode_dispatched"] = "Synchronized original trajectory"

     confirm_state(n, states, final, cancelled, names=active_names)
     confirm_state(n, states, [target, *map(float,q)], cancelled, names=active_names)

     if drop_hardware:
      check_cancel(cancelled)

      if abs(float(final[0]) - J1) > 1e-6:
       raise RuntimeError("DROP requires Z HOME")

      if gripper_command(n, arm, "status") != "CLOSED":
       raise RuntimeError("Gripper state changed before DROP")

      print("SHARED BIN: OPEN GRIPPER", flush=True)

      gripper_command(n, arm, "open")

      if gripper_command(n, arm, "status") != "OPEN":
       raise RuntimeError("DROP gripper state mismatch")

      check_cancel(cancelled)

      data["gripper_state"] = "OPEN"
      data["hardware_mode_dispatched"] = "Shared bin drop"

      print("CAPTURE DROP DONE", flush=True)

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
