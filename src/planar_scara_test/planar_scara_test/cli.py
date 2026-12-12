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
J1 = 0.
LIM = math.pi / 2  # Home reference
J2_LIMIT = math.radians(145)
J3_LIMIT = math.radians(155)
def load():
 p=Path(get_package_share_directory('chess_workcell_description'))/'config/workcell_bench_preview.yaml';d=Path(get_package_share_directory('dual_chess_description'))/'urdf/dual_chess.urdf.xacro';return Model(ET.fromstring(xacro.process_file(str(d),mappings={'geometry_file':str(p),'hardware_mode':'mock','include_board':'true'}).toxml())),Geometry.load(p)
def tcp(m,a,q):return m.fk(a+'_tool0',dict(zip([a+'_joint1',a+'_joint2',a+'_joint3'],[J1,*q])))
def ik(m, a, xy):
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
                if all(np.linalg.norm(r.x-z) > 1e-4
                       for z in out):
                    out.append(r.x)

    return out

def wait(n,f,t=20):
 rclpy.spin_until_future_complete(n,f,timeout_sec=t)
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

        rclpy.spin_once(n, timeout_sec=0.02)

    raise TimeoutError(f"Hardware status timeout: {wanted}")


def run(arm,candidates,execute,output,target_xy=None):
 rclpy.init();n=rclpy.create_node('planar_cli');states=[];n.create_subscription(JointState,'/joint_states',lambda x:states.append(x),10);tf=Buffer();TransformListener(tf,n)
 cancelled=[False]
 statuses={}
 hw_requested=False
 complete=False
 h=None
 stop_client=None

 def status_cb(msg):
  try:
   status=json.loads(msg.data)
   statuses[status['id']]=status
  except (ValueError, KeyError, TypeError):
   pass

 def cancel_cb(msg):
  cancelled[0]=True

 n.create_subscription(
     String,'/robot1/execution_status',status_cb,10
 )
 n.create_subscription(
     String,'/planar/cancel_execution',cancel_cb,10
 )
 try:
  deadline=time.monotonic()+10
  while not states and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.1)
  if not states:raise RuntimeError('No joint state; launch planar.launch.py first')
  names={x:i for i,x in enumerate(states[-1].name)};other='robot2'if arm=='robot1'else'robot1'
  if abs(states[-1].position[names[arm+'_joint1']]-J1)>1e-4:raise RuntimeError('J1 is not at fixed planar height')
  if any(abs(states[-1].position[names[other+f'_joint{i}']]-v)>1e-3 for i,v in ((1,J1),(2,LIM),(3,0))):raise RuntimeError('Inactive arm is not parked')
  client=n.create_client(GetMotionPlan,'/plan_kinematic_path')
  if not client.wait_for_service(timeout_sec=10):raise RuntimeError('MoveIt planner unavailable')
  chosen=None
  current = np.array([
      states[-1].position[names[arm+'_joint2']],
      states[-1].position[names[arm+'_joint3']]
  ])
  candidates = sorted(
      candidates,
      key=lambda q: np.linalg.norm(np.asarray(q)-current)
  )
  for q in candidates:
   check_cancel(cancelled)
   req=GetMotionPlan.Request();r=req.motion_plan_request;r.group_name=arm+'_planar';r.pipeline_id='ompl';r.planner_id='RRTConnectkConfigDefault';r.allowed_planning_time=8.;r.num_planning_attempts=3;r.max_velocity_scaling_factor=math.radians(30.0);r.max_acceleration_scaling_factor=.25;r.start_state.joint_state=states[-1]
   c=Constraints()
   for i,v in enumerate(q,2):c.joint_constraints.append(JointConstraint(joint_name=f'{arm}_joint{i}',position=float(v),tolerance_above=1e-4,tolerance_below=1e-4,weight=1.))
   r.goal_constraints=[c];res=wait(n,client.call_async(req)).motion_plan_response
   if res.error_code.val==1 and res.trajectory.joint_trajectory.points:chosen=(q,res.trajectory);break
  if not chosen:raise RuntimeError('No collision-free MoveIt trajectory for any IK solution')
  q,traj=chosen;data={'arm':arm,'planning_group':arm+'_planar','goal_rad':[J1,*map(float,q)],'executed':False,'joint_names':list(traj.joint_trajectory.joint_names),'j1_commanded':any(n.endswith('_joint1') for n in traj.joint_trajectory.joint_names),'points':[{'positions':list(p.positions),'time_s':duration(p.time_from_start)}for p in traj.joint_trajectory.points]}
  bridge=None

  hardware = (
      execute
      and arm == 'robot1'
      and os.environ.get(
          'SCARA_BRIDGE_MODE','DRY_RUN'
      ).upper() == 'HARDWARE'
  )

  if execute:
   check_cancel(cancelled)

   ac=ActionClient(
       n,ExecuteTrajectory,'/execute_trajectory'
   )

   if not ac.wait_for_server(timeout_sec=10):
    raise RuntimeError('MoveIt execution unavailable')

   token=None

   if hardware:
    token=uuid.uuid4().hex

    prepare_pub=n.create_publisher(
        JointTrajectory,
        '/robot1/prepare_trajectory',
        10
    )

    start_pub=n.create_publisher(
        String,
        '/robot1/start_trajectory',
        10
    )

    stop_client=n.create_client(
        Trigger,'/arduino/stop'
    )

    deadline=time.monotonic()+5

    while (
        prepare_pub.get_subscription_count()==0
        or start_pub.get_subscription_count()==0
    ):
     check_cancel(cancelled)

     if time.monotonic()>=deadline:
      raise RuntimeError('Arduino bridge unavailable')

     rclpy.spin_once(n,timeout_sec=.05)

    if not stop_client.wait_for_service(timeout_sec=3):
     raise RuntimeError('Arduino STOP unavailable')

    check_cancel(cancelled)

    # Use frame_id as an execution token only on
    # the private preparation topic.
    prepared=copy.deepcopy(traj.joint_trajectory)
    prepared.header.frame_id=token

    hw_requested=True
    prepare_pub.publish(prepared)

    wait_status(
        n,statuses,token,{"READY"},
        cancelled,10
    )

    print("HARDWARE BUFFER READY",flush=True)

   check_cancel(cancelled)

   h=wait(
       n,ac.send_goal_async(
           ExecuteTrajectory.Goal(trajectory=traj)
       )
   )

   if not h.accepted:
    raise RuntimeError('Execution rejected')

   check_cancel(cancelled)

   if hardware:
    start_pub.publish(String(data=token))

    data['hardware_mode_dispatched']=(
        'Buffered synchronized execution'
    )

   result_future=h.get_result_async()

   timeout=duration(
       traj.joint_trajectory.points[-1].time_from_start
   )+20

   deadline=time.monotonic()+timeout

   while True:
    check_cancel(cancelled)

    hw_done=not hardware

    if hardware:
     st=statuses.get(token,{})
     state=st.get('state')

     if state in ('FAILED','REJECTED'):
      raise RuntimeError(
          st.get('detail') or 'Hardware failed'
      )

     hw_done=state=='DONE'

    sim_done=result_future.done()

    if sim_done:
     result=result_future.result().result

     if result.error_code.val!=1:
      raise RuntimeError(
          f'Execution failed ({result.error_code.val})'
      )

    if sim_done and hw_done:
     break

    if time.monotonic()>=deadline:
     raise TimeoutError('Combined execution timeout')

    rclpy.spin_once(n,timeout_sec=.02)

   complete=True

   if hardware:
    data['hardware_done']=True
    print("SIMULATION DONE + HARDWARE DONE",flush=True)

   end=time.monotonic()+3
   while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
   names={x:i for i,x in enumerate(states[-1].name)};actual=[states[-1].position[names[arm+f'_joint{i}']]for i in (1,2,3)]
   if abs(actual[0]-J1)>1e-4 or max(abs(x-y)for x,y in zip(actual[1:],q))>2e-3:raise RuntimeError(f'Final state mismatch: {actual}')
   data.update(executed=True,actual_final_rad=actual)
   if target_xy is not None:
    end=time.monotonic()+2
    while time.monotonic()<end:
     rclpy.spin_once(n,timeout_sec=.05)
     try:
      t=tf.lookup_transform('world',arm+'_tool0',rclpy.time.Time());live=np.array([t.transform.translation.x,t.transform.translation.y]);break
     except Exception: pass
    else: raise RuntimeError('Live TCP TF unavailable')
    data['live_tcp_world_xy_m']=live.tolist();data['live_tcp_xy_error_mm']=float(np.linalg.norm(live-np.asarray(target_xy))*1000.)
  if output:Path(output).parent.mkdir(parents=True,exist_ok=True);Path(output).write_text(json.dumps(data,indent=2)+'\n')
  print(json.dumps(data,indent=2));return data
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

  n.destroy_node()
  if rclpy.ok():
   rclpy.shutdown()
def main():
 p=argparse.ArgumentParser();p.add_argument('--arm',choices=['robot1','robot2'],default='robot1');p.add_argument('--execute',action='store_true');p.add_argument('--output');s=p.add_subparsers(dest='mode',required=True);j=s.add_parser('joint');j.add_argument('--j2',type=float,required=True);j.add_argument('--j3',type=float,required=True);xy=s.add_parser('xy');xy.add_argument('--x',type=float,required=True);xy.add_argument('--y',type=float,required=True);sq=s.add_parser('square');sq.add_argument('square');s.add_parser('home');a=p.parse_args();m,g=load()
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
 try: run(a.arm,qs,a.execute,a.output,target)
 except Exception as e: print(f'ERROR: {e}'); return 1
 return 0
