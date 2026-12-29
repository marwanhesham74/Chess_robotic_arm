"""RViz square markers and a Qt control window for the planar MoveIt test."""
import json, math, os, subprocess, sys
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from interactive_markers.menu_handler import MenuHandler
from PyQt5 import QtWidgets, QtCore
from ament_index_python.packages import get_package_share_directory
from chess_motion_interface.geometry import Geometry
from .cli import load as load_model, ik as solve_ik

class BoardNode(Node):
 def __init__(self):
  super().__init__('planar_interactive_controls');p=Path(os.environ.get('SCARA_GEOMETRY_FILE', str(Path(get_package_share_directory('chess_workcell_description'))/'config/workcell_bench_preview.yaml')));self.g=Geometry.load(p);self.arm='robot1';self.selected='';self.capture_markers={};self.target_pub=self.create_publisher(String,'/planar/selected_square',10);self.pub=self.create_publisher(MarkerArray,'/planar/debug_markers',10);self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.server=InteractiveMarkerServer(self,'planar_square_picker');self.menu=MenuHandler();self.build_markers();self.create_timer(.15,self.publish_live)
 def world(self,s,z=0.0):return self.g.square(s,z)
 def build_markers(self):
  for rank in range(1,9):
   for f in 'abcdefgh':
    s=f'{f}{rank}';q=self.world(s,.002);im=__import__('visualization_msgs.msg',fromlist=['InteractiveMarker']).InteractiveMarker();im.name=s;im.description=s;im.header.frame_id='world';im.pose.position.x,im.pose.position.y,im.pose.position.z=map(float,q);im.scale=.034
    c=__import__('visualization_msgs.msg',fromlist=['InteractiveMarkerControl']).InteractiveMarkerControl();c.name='select';c.interaction_mode=c.BUTTON;c.always_visible=True;mk=Marker();mk.type=Marker.CUBE;mk.scale.x=mk.scale.y=.032;mk.scale.z=.002;mk.color.r=.1;mk.color.g=.3;mk.color.b=.9;mk.color.a=.18;c.markers=[mk];im.controls.append(c);self.server.insert(im,feedback_callback=self.feedback)
  self.server.applyChanges()
 def feedback(self,fb):
  if fb.event_type in (fb.BUTTON_CLICK,fb.MOUSE_DOWN):self.select(fb.marker_name)
 def select(self,s):self.selected=s;m=String();m.data=json.dumps({'square':s,'arm':self.arm,'world_xy_m':self.world(s)[:2].tolist()});self.target_pub.publish(m);self.get_logger().info(f'Selected {s} for {self.arm}: {self.world(s)[:2]}')
 def publish_live(self):
  a=MarkerArray();now=self.get_clock().now().to_msg();i=0
  for rank in range(1,9):
   for f in 'abcdefgh':
    s=f'{f}{rank}';m=Marker();m.header.frame_id='world';m.header.stamp=now;m.ns='square_labels';m.id=i;m.type=Marker.TEXT_VIEW_FACING;m.action=Marker.ADD;p=self.world(s,.016);m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p);m.scale.z=.009;m.color.r=m.color.g=m.color.b=1.;m.color.a=1.;m.text=s;a.markers.append(m);i+=1
  if self.selected:
   m=Marker();m.header.frame_id='world';m.ns='selected';m.id=1;m.type=Marker.CUBE;m.action=Marker.ADD;p=self.world(self.selected,.012);m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p);m.scale.x=m.scale.y=.034;m.scale.z=.003;m.color.g=1.;m.color.a=.55;a.markers.append(m)
  for arm,color in [('robot1',(0.,.8,0.)),('robot2',(0.,.5,1.))]:
   base=self.g.raw['mounts'][arm]['position'];lab=Marker();lab.header.frame_id='world';lab.ns='robot_labels';lab.id=len(a.markers)+100;lab.type=Marker.TEXT_VIEW_FACING;lab.action=Marker.ADD;lab.pose.position.x,lab.pose.position.y,lab.pose.position.z=base[0],base[1],.48;lab.scale.z=.025;lab.color.r,lab.color.g,lab.color.b=color;lab.color.a=1.;lab.text=arm.upper();a.markers.append(lab)
   try:t=self.tf.lookup_transform('world',arm+'_front_shaft',rclpy.time.Time());x,y,z=t.transform.translation.x,t.transform.translation.y,t.transform.translation.z
   except Exception:continue
   m=Marker();m.header.frame_id='world';m.ns='tcp';m.id=len(a.markers)+1;m.type=Marker.SPHERE;m.action=Marker.ADD;m.pose.position.x,m.pose.position.y,m.pose.position.z=x,y,z;m.scale.x=m.scale.y=m.scale.z=.012;m.color.r,m.color.g,m.color.b=color;m.color.a=1.;a.markers.append(m)
   l=Marker();l.header.frame_id='world';l.ns='tcp_projection';l.id=len(a.markers)+1;l.type=Marker.LINE_STRIP;l.action=Marker.ADD;l.scale.x=.002;l.color.r,l.color.g,l.color.b=color;l.color.a=.9;l.points=[Point(x=x,y=y,z=z),Point(x=x,y=y,z=.08)];a.markers.append(l)
  for axis,(col,vec) in [('X',((1.,0.,0.),(.12,0.,0.))),('Y',((0.,1.,0.),(0.,.12,0.)))]:
   l=Marker();l.header.frame_id='world';l.ns='board_axes';l.id=500+len(a.markers);l.type=Marker.ARROW;l.action=Marker.ADD;l.scale.x=.003;l.scale.y=.006;l.scale.z=.006;l.color.r,l.color.g,l.color.b=col;l.color.a=1.;l.points=[Point(x=0.,y=0.,z=.082),Point(x=vec[0],y=vec[1],z=.082)];a.markers.append(l)
  # Symbolic captured-piece markers; the existing MoveIt scene is unchanged.
  for arm in ('robot1','robot2'):
   for slot in range(self.g.raw['capture_bins'][arm]['slots']):
    m=Marker();m.header.frame_id='world';m.header.stamp=now;m.ns='capture_bins_'+arm;m.id=slot
    symbol=self.capture_markers.get((arm,slot))
    if symbol is None:
     m.action=Marker.DELETE
    else:
     p=self.g.world(self.g.bin_local(arm,slot));m.action=Marker.ADD;m.type=Marker.TEXT_VIEW_FACING
     m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p)
     m.pose.position.z+=.015;m.pose.orientation.w=1.;m.scale.z=.012;m.text=symbol
     m.color.r=1.;m.color.g=.8;m.color.b=.3;m.color.a=1.
    a.markers.append(m)
  self.pub.publish(a)

class Window(QtWidgets.QWidget):
 def __init__(self,node):
  super().__init__();self.n=node;self.model,self.geom=load_model();self.setWindowTitle('Planar SCARA Controls');lay=QtWidgets.QVBoxLayout(self);row=QtWidgets.QHBoxLayout();self.arm=QtWidgets.QComboBox();self.arm.addItems(['robot1','robot2']);row.addWidget(self.arm);self.status=QtWidgets.QLabel('Select a square; selection does not execute.');row.addWidget(self.status);lay.addLayout(row);grid=QtWidgets.QGridLayout();self.buttons={}
  for r in range(8):
   for c in range(8):
    s=f'{chr(97+c)}{8-r}';b=QtWidgets.QPushButton(s);b.clicked.connect(lambda _,s=s:self.choose(s));grid.addWidget(b,r,c);self.buttons[s]=b
  lay.addLayout(grid)
  self.piece=QtWidgets.QComboBox()
  self.piece.addItems(['Hover only','pawn','knight','rook','bishop','king','queen'])
  lay.addWidget(self.piece)
  self.exec=QtWidgets.QCheckBox('Auto-execute selected square');lay.addWidget(self.exec)
  angles=QtWidgets.QFormLayout();self.j2=QtWidgets.QDoubleSpinBox();self.j3=QtWidgets.QDoubleSpinBox()
  self.j2.setRange(-145,145)
  self.j3.setRange(-155,155)
  for x in (self.j2,self.j3):
   x.setDecimals(3)
   x.setSuffix(' deg')
  angles.addRow('J2 target',self.j2);angles.addRow('J3 target',self.j3);lay.addLayout(angles)
  self.joint_plan=QtWidgets.QPushButton('Plan joint target');self.joint_plan.clicked.connect(lambda:self.run(['--arm',self.arm.currentText(),'joint','--j2',str(self.j2.value()),'--j3',str(self.j3.value())]));lay.addWidget(self.joint_plan)
  self.plan=QtWidgets.QPushButton('Plan selected');self.plan.clicked.connect(lambda:self.run_selected(False));lay.addWidget(self.plan);self.execute=QtWidgets.QPushButton('Plan & Execute selected');self.execute.clicked.connect(lambda:self.run_selected(True));lay.addWidget(self.execute);self.home=QtWidgets.QPushButton('Return selected robot home');self.home.clicked.connect(self.do_home);lay.addWidget(self.home)
  self.stop=QtWidgets.QPushButton('Stop / cancel');self.stop.clicked.connect(self.cancel);lay.addWidget(self.stop)
  self.cancel_requested=False

  self.cancel_pub=self.n.create_publisher(
      String,'/planar/cancel_execution',10
  )

  self.motion_timer=QtCore.QTimer(self)

  self.motion_timer.timeout.connect(
      self.monitor_motion
  )

 def choose(self,s):
  self.n.arm=self.arm.currentText();self.n.select(s);p=self.n.world(s);sol=solve_ik(self.model,self.n.arm,p[:2]);angles='; '.join(f'({math.degrees(q[0]):.1f}°, {math.degrees(q[1]):.1f}°)' for q in sol);self.status.setText(f'{self.n.arm} {s}: XY ({p[0]:.4f}, {p[1]:.4f}) m | reachable={bool(sol)} | IK {angles or "none"}')
  if self.exec.isChecked():self.run_selected(True)
 def run_selected(self,execute):
  if self.n.selected:self.run(['--arm',self.arm.currentText(),*(['--execute'] if execute else []),'square',self.n.selected,*(['--piece',self.piece.currentText()] if self.piece.currentText()!='Hover only' else [])])
 def run(self,args):
  if getattr(self,'proc',None) and self.proc.poll() is None:
   self.status.setText('BUSY — wait for current movement')
   return

  self.cancel_requested=False

  self.proc=subprocess.Popen(
      ['ros2','run','planar_scara_test','planar_cli',*args],
      env=os.environ.copy()
  )

  self.status.setText('Planning / executing...')

  self.motion_timer.start(100)

 def monitor_motion(self):
  if not getattr(self,'proc',None):
   self.motion_timer.stop()
   return

  code=self.proc.poll()

  if code is None:
   if self.cancel_requested:
    self.cancel_pub.publish(String(data='CANCEL'))
   return

  self.motion_timer.stop()

  if self.cancel_requested:
   self.status.setText(
       'Cancelled — verify state and recalibrate hardware'
   )
  elif code==0:
   self.status.setText('DONE — ready for next movement')
  else:
   self.status.setText(
       'FAILED — check terminal before moving again'
   )

  self.cancel_requested=False

 def cancel(self):
  if getattr(self,'proc',None) and self.proc.poll() is None:
   self.cancel_requested=True
   self.cancel_pub.publish(String(data='CANCEL'))
   self.status.setText('Cancellation requested...')

 def closeEvent(self,event):
  if getattr(self,'proc',None) and self.proc.poll() is None:
   self.cancel()
   event.ignore()
  else:
   event.accept()

 def do_home(self):self.run(['--arm',self.arm.currentText(),'--execute','home'])
def main():
 rclpy.init();n=BoardNode();app=QtWidgets.QApplication(sys.argv);w=Window(n);w.resize(560,500);w.show();timer=QtCore.QTimer();timer.timeout.connect(lambda: rclpy.spin_once(n, timeout_sec=0.0) if rclpy.ok() else app.quit());timer.start(30);rc=app.exec_();timer.stop();n.destroy_node();rclpy.try_shutdown();return rc
