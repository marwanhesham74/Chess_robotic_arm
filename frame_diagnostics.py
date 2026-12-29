"""Visual-only live TF/FK and collision-checked planning diagnostics. No execution APIs."""
import json, math, threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from geometry_msgs.msg import Point, PointStamped
from visualization_msgs.msg import Marker, MarkerArray
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint, DisplayTrajectory
from planar_scara_test.cli import load, ik

class Diagnostics(Node):
    def __init__(self):
        super().__init__('scara_frame_diagnostics')
        self.declare_parameter('square','a8');self.declare_parameter('arm','robot1')
        self.arm=self.get_parameter('arm').value;self.square=self.get_parameter('square').value.lower()
        self.model,self.geometry=load();self.tf=Buffer();self.listener=TransformListener(self.tf,self)
        self.states=None;self.planned=None;self.report={};self.pending=False;self.candidates=[];self.worker=False
        self.pub=self.create_publisher(MarkerArray,'/scara_diagnostics/markers',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.info=self.create_publisher(String,'/scara_diagnostics/report',10)
        self.preview=self.create_publisher(DisplayTrajectory,'/display_planned_path',10)
        self.create_subscription(JointState,'/joint_states',self.state,10)
        self.create_subscription(String,'/scara_diagnostics/select_square',lambda msg:self.select(msg.data),10)
        self.create_subscription(String,'/planar/selected_square',self.gui_selection,10)
        self.create_subscription(PointStamped,'/clicked_point',self.clicked,10)
        self.planner=self.create_client(GetMotionPlan,'/plan_kinematic_path')
        self.declare_parameter('preview_planning', True)
        self.preview_planning = self.get_parameter('preview_planning').value
        self.create_timer(.25,self.tick)
        self.select(self.square)
    def state(self,msg):self.states=msg
    def gui_selection(self,msg):
        try:
            selection=json.loads(msg.data);arm=selection.get('arm','robot1')
            if arm not in ('robot1','robot2'):return
            # Highlight immediately even if a prior diagnostic request is busy.
            self.arm=arm;self.square=selection['square'].lower();self.geometry.square(self.square,0)
            self.planned=None;self.report={'square':self.square,'arm':arm,'status':'GUI selection; use GUI Plan/Execute'}
            self.pending=False;self.candidates=[]
        except (ValueError,KeyError,TypeError):self.get_logger().warning('Invalid GUI selection')
    def select(self,square):
        square=square.lower().strip()
        try:self.geometry.square(square,0)
        except ValueError:self.get_logger().warning('Expected a1..h8');return
        if self.pending or self.worker:self.get_logger().warning('Planning busy; select again after completion');return
        self.square=square;self.planned=None;self.report={'square':square,'status':'waiting for live joints/planner'};self.candidates=[];self.pending=True
    def clicked(self,msg):
        if msg.header.frame_id!='world':self.get_logger().warning('Publish clicked point in world frame');return
        p=np.linalg.inv(self.geometry.T)@np.array([msg.point.x,msg.point.y,msg.point.z,1.]);b=self.geometry.raw['board']
        f=int(math.floor(p[0]/b['square_size_x']+4));r=int(math.floor(p[1]/b['square_size_y']+4))
        if 0<=f<8 and 0<=r<8:self.select(chr(97+f)+str(r+1))
    def matrix(self,frame):
        t=self.tf.lookup_transform('world',frame,rclpy.time.Time()).transform
        T=np.eye(4);T[:3,:3]=Rotation.from_quat([t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]).as_matrix();T[:3,3]=[t.translation.x,t.translation.y,t.translation.z];return T
    def request_plan(self):
        if not self.states or not self.planner.service_is_ready():return
        if not self.candidates:
            self.worker=True;self.pending=False
            def solve():
                try:
                    qs=ik(self.model,self.arm,self.geometry.square(self.square,0)[:2]);values=dict(zip(self.states.name,self.states.position));cur=np.array([values[self.arm+'_joint2'],values[self.arm+'_joint3']]);self.candidates=sorted(qs,key=lambda q:np.linalg.norm(q-cur))
                    self.report['ik_solutions_deg']=[np.degrees(q).tolist() for q in self.candidates]
                    self.pending=bool(self.candidates)
                    if not self.pending:self.report['status']='no mathematical IK solution'
                except Exception as e:self.report['status']=str(e)
                finally:self.worker=False
            threading.Thread(target=solve,daemon=True).start();return
        states=dict(zip(self.states.name,self.states.position));other='robot2' if self.arm=='robot1' else 'robot1'
        if any(abs(states.get(other+f'_joint{i}',999)-v)>1e-3 for i,v in [(1,0),(2,np.pi/2),(3,0)]):self.report['status']='inactive arm not parked';self.pending=False;return
        if abs(states.get(self.arm+'_joint1',999))>1e-6:self.report['status']='J1 not zero';self.pending=False;return
        q=self.candidates.pop(0);req=GetMotionPlan.Request();r=req.motion_plan_request;r.group_name=self.arm+'_planar';r.pipeline_id='ompl';r.planner_id='RRTConnectkConfigDefault';r.allowed_planning_time=8.;r.num_planning_attempts=3;r.max_velocity_scaling_factor=math.radians(30);r.max_acceleration_scaling_factor=.25;r.start_state.joint_state=self.states
        c=Constraints()
        for i,v in enumerate(q,2):c.joint_constraints.append(JointConstraint(joint_name=self.arm+f'_joint{i}',position=float(v),tolerance_above=1e-4,tolerance_below=1e-4,weight=1.))
        r.goal_constraints=[c];self.pending=False;self.report['status']='planning';future=self.planner.call_async(req);future.add_done_callback(lambda f:self.plan_result(f))
    def plan_result(self,future):
        try:
            response=future.result().motion_plan_response
            if response.error_code.val!=1 or not response.trajectory.joint_trajectory.points:
                if self.candidates:self.pending=True
                else:self.report['status']='all candidate plans rejected'
                return
            trajectory=response.trajectory;jt=trajectory.joint_trajectory
            if set(jt.joint_names)!={self.arm+'_joint2',self.arm+'_joint3'}:raise ValueError('non-planar result')
            self.planned=dict(zip(self.states.name,self.states.position));self.planned.update(zip(jt.joint_names,jt.points[-1].positions))
            q=np.degrees([self.planned[self.arm+'_joint2'],self.planned[self.arm+'_joint3']]);hw=q-[90,0];steps=np.copysign(np.floor(np.abs(hw*3200/360)+.5),hw).astype(int)
            self.report.update(status='collision-checked plan only',model_deg=q.tolist(),hardware_deg=hw.tolist(),absolute_steps_J2_X_J3_Y=steps.tolist())
            display=DisplayTrajectory();display.trajectory_start=response.trajectory_start;display.trajectory=[trajectory];self.preview.publish(display)
            self.get_logger().info(json.dumps(self.report))
        except Exception as e:self.report['status']='planning error: '+str(e)
    def tick(self):
        if self.pending and self.preview_planning:
            self.request_plan()
        arr=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;arr.markers.append(clear)
        def marker(p,label,color,size=.009):
            for text in [False,True]:
                m=Marker();m.header.frame_id='world';m.ns='frames';m.id=len(arr.markers);m.type=Marker.TEXT_VIEW_FACING if text else Marker.SPHERE;m.action=Marker.ADD;m.pose.orientation.w=1.;m.pose.position=Point(x=float(p[0]),y=float(p[1]),z=float(p[2])+(0.012 if text else 0));m.scale.x=m.scale.y=size;m.scale.z=.008 if text else size;m.color.r,m.color.g,m.color.b=color;m.color.a=1.;m.text=label;arr.markers.append(m)
        def line(a,b,label,color):
            m=Marker();m.header.frame_id='world';m.ns='distances';m.id=len(arr.markers);m.type=Marker.LINE_LIST;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=.0015;m.color.r,m.color.g,m.color.b=color;m.color.a=1.;m.points=[Point(x=float(p[0]),y=float(p[1]),z=float(p[2])) for p in [a,b]];arr.markers.append(m);marker((a+b)/2,label,color,.002)
        marker(self.geometry.world([0,0,0]),'board center',(1.,1.,1.))
        target=self.geometry.square(self.square,0)
        for rank in '12345678':
            for file in 'abcdefgh':
                s=file+rank;marker(self.geometry.square(s,0),s,(0.,1.,0.) if s==self.square else (.7,.7,.7),.004)
        errors={}
        if self.states:
            q=dict(zip(self.states.name,self.states.position))
            for arm in ['robot1','robot2']:
                positions={}
                for suffix,label,color in [('base_link','base',(1.,.5,0.)),('link2','J2 shoulder',(0.,1.,0.)),('link3','J3 elbow',(0.,.5,1.)),('link4','C3 joint4 datum',(1.,0.,1.)),('link5','final link origin',(.6,.3,1.)),('tool0','OLD TCP',(1.,0.,0.)),('front_shaft','FRONT SHAFT',(0.,1.,0.))]:
                    try:
                        T=self.matrix(arm+'_'+suffix);p=T[:3,3];positions[suffix]=p;marker(p,arm+' '+label,color)
                        errors[arm+'_'+suffix]=float(np.linalg.norm(p-self.model.fk(arm+'_'+suffix,q))*1000)
                    except Exception:continue
                try:
                    T=self.matrix(arm+'_base_link');seat=(T@np.array([.003099998567,.437521308661,.098100001835,1]))[:3];marker(seat,arm+' circular face center',(0.,1.,1.));line(seat,positions['base_link'],f'{np.linalg.norm(seat-positions["base_link"])*1000:.2f} mm',(1.,.5,0.))
                    if arm==self.arm and 'front_shaft' in positions:
                        live=positions['front_shaft'];projection=live.copy();projection[2]=target[2]+.003
                        error=(live-target)[:2]*1000;self.report['live_tcp_xy_error_mm']=error.tolist()
                        line(target+np.array([0,0,.003]),projection,f'SHAFT XY {np.linalg.norm(error):.2f} mm',(1.,0.,0.))
                    for a,b in [('link2','link3'),('link3','front_shaft'),('link5','tool0')]:
                        if a in positions and b in positions:line(positions[a],positions[b],f'{np.linalg.norm(positions[a]-positions[b])*1000:.2f} mm',(.5,.5,.5))
                    T=self.matrix(arm+'_link5')
                    for label,p in [('C1 bbox center',[.007,-.01435,0]),('C2 end center',[.007,0,0])]:marker((T@np.array([*p,1]))[:3],arm+' '+label+' UNVERIFIED',(0.,1.,1.))
                except Exception:pass
        if self.planned:
            points={}
            for link in ['front_shaft','tool0','link5','link4']:points[link]=self.model.fk(self.arm+'_'+link,self.planned)
            T=self.model.matrix(self.arm+'_link5',self.planned)
            for label,p in [('C1',[.007,-.01435,0]),('C2',[.007,0,0])]:points[label]=(T@np.array([*p,1]))[:3]
            self.report['planned_points_world_m']={k:v.tolist() for k,v in points.items()};self.report['planned_xy_error_mm']={k:((p-target)[:2]*1000).tolist() for k,p in points.items()}
            for label,p in points.items():
                marker(p,'PLANNED '+label,(1.,1.,0.));projection=p.copy();projection[2]=target[2]+.002;line(target+np.array([0,0,.002]),projection,label+' XY '+str(np.round((p-target)[:2]*1000,2))+' mm',(1.,1.,0.))
        self.report['live_TF_vs_FK_mm']=errors;self.report['desired_world_m']=target.tolist();self.pub.publish(arr);self.info.publish(String(data=json.dumps(self.report)))

def main():
    rclpy.init();n=Diagnostics()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
