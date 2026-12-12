# Dual SCARA Chess Control — technical development handover

This repository contains the Humble planar bench implementation and a merge reference for the original Jazzy chess stack. The comparison baseline is **7aa8ab2** in the original Chess_Robot_New repository. Humble migration commit **223a649** predates that baseline: it is historical context, not a new difference against 7aa8ab2. Intermediate backups under planar_test_ws/backup establish the development sequence; they are not shipped here.

## Contents

1. [Scope, evidence and validation](#scope-evidence-and-validation)
2. [Seven-package responsibilities](#seven-package-responsibilities)
3. [Humble compatibility](#humble-compatibility)
4. [Robot model and J3 alignment](#robot-model-and-j3-alignment)
5. [Measured workcell and coordinate frames](#measured-workcell-and-coordinate-frames)
6. [Home and calibration](#home-and-calibration)
7. [Expanded limits](#expanded-limits)
8. [Numerical IK and solution selection](#numerical-ik-and-solution-selection)
9. [Planar MoveIt planning and speed](#planar-moveit-planning-and-speed)
10. [Arduino wiring and conversion](#arduino-wiring-and-conversion)
11. [From MOVE to buffered Timer1 execution](#from-move-to-buffered-timer1-execution)
12. [Serial protocol and validation](#serial-protocol-and-validation)
13. [ROS-native bridge](#ros-native-bridge)
14. [Preparation, start and completion](#preparation-start-and-completion)
15. [GUI locking and cancellation](#gui-locking-and-cancellation)
16. [File-by-file Jazzy integration](#file-by-file-jazzy-integration)
17. [Build and operation](#build-and-operation)
18. [Limitations and validation boundaries](#limitations-and-validation-boundaries)

## Scope, evidence and validation

The final source, baseline tree, original Git history and intermediate backups were inspected. Do not treat historical test results as proof of physical travel or Jazzy compatibility. The prior preparation session reproduced mathematical XY IK for **64/64 squares on each robot**, expanded Xacro through the actual model loader, built seven packages and compiled firmware. Eleven bridge tests passed using an in-memory transport. Those tests exercise bridge methods, not a powered robot or complete GUI/RViz execution. This documentation update changes no functional source.

## Seven-package responsibilities

|Package|Responsibility|Integration boundary|
|---|---|---|
|chess_workcell_description|Measured bench/platform/board CAD and geometry YAML|Merge profile selection; preserve other profiles|
|dual_chess_description|Two SCARA Xacros, CAD resources and robot description launch|Merge joint changes deliberately|
|dual_chess_moveit_config|SRDF groups, limits, OMPL and trajectory controller configuration|Retain full-axis groups alongside planar groups|
|chess_motion_interface|Shared geometry/FK and full chess motion adapter|Keep gameplay/gripper/vertical behavior|
|chess_brain_handover|Chess rules/schema and engine adapter imported by motion modules|Required dependency; do not replace team vision/engine integration|
|planar_scara_test|Numerical XY IK, square selection, GUI and paired execution orchestration|New planar-only package|
|scara_hardware_bridge|Single ROS-native serial owner and buffered Robot1 executor|New hardware boundary; Robot2 remains simulated|

## Humble compatibility

Original Jazzy development was adapted in commit 223a649. The changes affect rclpy executor shutdown and OMPL parameter layout. They are already included in 7aa8ab2. On Jazzy, compare the destination's supported executor and planning-pipeline schemas before copying these compatibility edits. Dependencies include rclpy, MoveIt messages/services/actions and OMPL configuration. No Jazzy build was performed.

The actual historical Git diff is reproduced below; minus/plus lines are the original/updated implementation:
```diff
commit 223a649359f30bc6148a894627915f48bcb34507
Author: Omar Ahmed Gouda <omar.a7med.Bis@gmail.com>

    Migrate MoveIt and rclpy compatibility to Humble

diff --git a/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/chess_motion_interface/chess_motion_interface/node.py b/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/chess_motion_interface/chess_motion_interface/node.py
index 98731df..1fcd2b8 100644
--- a/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/chess_motion_interface/chess_motion_interface/node.py
+++ b/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/chess_motion_interface/chess_motion_interface/node.py
@@ -93,7 +93,6 @@ class MotionNode(Node):
         self.create_subscription(String,'/chess/vision/pieces',self.on_piece_observation,10)
         self.syncing_derived_parameters = False
         self.add_on_set_parameters_callback(self.on_parameters)
-        self.add_post_set_parameters_callback(self.sync_derived_parameters)
         self.create_timer(.1,self.publish_frames)
         self.create_timer(.5,self.readiness)
         self.worker = threading.Thread(target=self.bootstrap,daemon=True)
@@ -204,6 +203,9 @@ class MotionNode(Node):
             self.revision += 1
             self.publish_geometry()
             self.event('geometry_updated',reachability_requires_recheck=True)
+            # Humble only provides the pre-set callback API.  Mirror the
+            # Jazzy post-set hook after the accepted geometry is installed.
+            self.sync_derived_parameters(parameters)
             return SetParametersResult(successful=True)
         except Exception as exc:
             if scene_changed:
diff --git a/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/dual_chess_moveit_config/config/ompl_planning.yaml b/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/dual_chess_moveit_config/config/ompl_planning.yaml
index 81abff8..841853d 100644
--- a/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/dual_chess_moveit_config/config/ompl_planning.yaml
+++ b/Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src/dual_chess_moveit_config/config/ompl_planning.yaml
@@ -1,10 +1,12 @@
-planning_plugins:
-- ompl_interface/OMPLPlanner
-request_adapters:
-- default_planning_request_adapters/ResolveConstraintFrames
-- default_planning_request_adapters/ValidateWorkspaceBounds
-- default_planning_request_adapters/CheckStartStateBounds
-- default_planning_request_adapters/CheckStartStateCollision
+planning_plugin: ompl_interface/OMPLPlanner
+# MoveIt 2 Humble reads the adapter chain as one string.  Jazzy accepts a
+# string array here, but Humble aborts move_group before planning starts.
+request_adapters: >-
+  default_planner_request_adapters/AddTimeOptimalParameterization
+  default_planner_request_adapters/ResolveConstraintFrames
+  default_planner_request_adapters/FixWorkspaceBounds
+  default_planner_request_adapters/FixStartStateBounds
+  default_planner_request_adapters/FixStartStateCollision
 response_adapters:
 - default_planning_response_adapters/AddTimeOptimalParameterization
 - default_planning_response_adapters/ValidateSolution

```

## Robot model and J3 alignment

Source: [scara_v2.macro.xacro](src/dual_chess_description/urdf/arm/scara_v2.macro.xacro), joint ${prefix}joint3.

The J3 origin translation remains `0 -0.16 0.04065`. Its yaw changes from `-2.8496` to `-3.141592653589793`; roll stays `3.1416`, pitch stays zero. This aligns the planar joint convention used by URDF-based FK/IK. It is a model reference change, not a measured certification of physical CAD alignment. Merge the origin explicitly into Jazzy; revalidate visual/FK axes before commanding hardware. Preserve TCP geometry and measured mounts.

Before:
```xml
<origin xyz="0 -0.16 0.04065" rpy="3.1416 0 -2.8496" />
```
After:
```xml
<origin xyz="0 -0.16 0.04065" rpy="3.1416 0 -3.141592653589793" />
```

## Measured workcell and coordinate frames

The bench profile is authoritative for this planar launch. Geometry.square maps algebraic square centers through the measured board transform; robot identity does not reverse ranks. World XY metres are the CLI Cartesian reference. The tool0 frame is the FK endpoint. Keep board dimensions, transforms and mesh resources together; never flip board orientation to compensate for a motor convention.

Current measured configuration (merge values as a profile, not as a global replacement):

```yaml
# Bench geometry from drawing/photos. Slide datum, gripper/TCP and heights are provisional.
board:
  length: 0.3
  width: 0.3
  square_size_x: 0.035
  square_size_y: 0.035
  thickness: 0.01
  surface_height: 0.01
  position:
  - 0.0
  - 0.0
  - 0.0
  rpy:
  - 0.0
  - 0.0
  - -1.5707963267948966
  grid_mode: fit_board
  border_x: 0.01
  border_y: 0.01
support:
  enabled: false
  size:
  - 0.24
  - 0.24
  - 0.01
  position:
  - 0.0
  - 0.0
  - -0.005
  rpy:
  - 0.0
  - 0.0
  - 0.0
mounts:
  robot1:
    position:
    - -0.30189999022006087
    - -0.0030999878397076127
    - 0.40452133173637606
    rpy:
    - 0.0
    - 0.0
    - 1.5707963267948966
  robot2:
    position:
    - 0.3018999588249267
    - 0.0031000092937457265
    - 0.40452133173637606
    rpy:
    - 0.0
    - 0.0
    - -1.5707963267948966
tool:
  position:
  - 0.007
  - -0.0287
  - 0.0
pieces:
  heights:
    p: 0.018
    n: 0.022
    b: 0.024
    r: 0.02
    q: 0.025
    k: 0.026
  radius: 0.003
motion:
  grasp_fraction: 0.65
  approach_clearance: 0.012
  transfer_clearance: 0.012
  place_clearance: 0.001
  velocity_scale: 0.4
  acceleration_scale: 0.4
  cartesian_step: 0.002
  minimum_cartesian_fraction: 1.0
  operator_timeout: 120.0
  max_board_tilt: 0.035
  grasp_search_fractions:
  - 0.8
  - 0.9
  - 0.98
  - 1.0
  home:
    robot1:
    - 0.0
    - 1.5707963267948966
    - 0.0
    robot2:
    - 0.0
    - 1.5707963267948966
    - 0.0
capture_bins:
  robot1:
    origin:
    - 0.16
    - -0.042
    - 0.025
    step:
    - 0.0
    - 0.012
    - 0.0
    row_step:
    - 0.012
    - 0.0
    - 0.0
    columns: 8
    slots: 16
  robot2:
    origin:
    - -0.16
    - -0.042
    - 0.025
    step:
    - 0.0
    - 0.012
    - 0.0
    row_step:
    - -0.012
    - 0.0
    - 0.0
    columns: 8
    slots: 16
workcell:
  enabled: true
  mesh: controle_box_refined.STL
  position:
  - -0.522123332705935
  - -0.689524212328646
  - -1.11365698223419
  rpy:
  - -1.5707963267948966
  - 0.0
  - 0.0
  use_cad_board: false
mounting_evidence:
  reference_frame: world
  yaw_status: 'Bench photo: carriage-side brackets face the board along the seat axis;
    exact clocking unmeasured.'
  assignment_status: Robot1/White on A and robot2/Black on B in this simulation profile.
  robot1_seat: A
  assignment_confirmed: false
gazebo:
  position_controllers:
    joint1:
      p_gain: 10000.0
      i_gain: 1000.0
      d_gain: 200.0
      i_max: 20.0
      i_min: -20.0
      cmd_max: 100.0
      cmd_min: -100.0
arm_preview:
  base_mesh: base_link_bench_500.STL
  slide_origin_offset_y: 0.245
  guide_length_m: 0.5
```

The actual coordinate implementation follows. This is the reference to merge with the original geometry helper; preserve existing square/grasp height users in the full stack.

```python
"""Shared board mapping. All dimensions are configurable simulation placeholders."""
import copy
import array
import math
import numpy as np
import yaml
from scipy.spatial.transform import Rotation


def matrix(position, rpy):
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = position
    return t


class Geometry:
    def __init__(self, raw):
        def canonical(value):
            if isinstance(value,dict):return {k:canonical(v) for k,v in value.items()}
            if isinstance(value,(list,tuple,array.array,np.ndarray)):return [canonical(v) for v in value]
            if isinstance(value,np.generic):return value.item()
            return copy.deepcopy(value)
        self.raw = canonical(raw)
        b = self.raw['board']
        if b.get('grid_mode', 'square_size') not in ['fit_board','square_size']:
            raise ValueError('grid_mode must be fit_board or square_size')
        for key in ['border_x','border_y']:
            if key in b and (not math.isfinite(b[key]) or b[key] < 0):
                raise ValueError('board borders must be finite and nonnegative')
        if b.get('grid_mode') == 'fit_board':
            b['square_size_x'] = (b['length']-2*b['border_x'])/8
            b['square_size_y'] = (b['width']-2*b['border_y'])/8
        def positive(value, label):
            if not math.isfinite(float(value)) or float(value) <= 0:
                raise ValueError(f'{label} must be finite and positive')
        for key in ['length', 'width', 'square_size_x', 'square_size_y', 'thickness', 'surface_height']:
            positive(b[key], 'board.' + key)
        if b['length'] < 8*b['square_size_x'] or b['width'] < 8*b['square_size_y']:
            raise ValueError('board length/width must contain eight configured squares')
        if b['surface_height'] > b['thickness']:
            raise ValueError('playing surface cannot exceed board thickness')
        for section in [b, self.raw['support'], *self.raw['mounts'].values()]:
            for key in ['position', 'rpy']:
                if len(section[key]) != 3 or not all(math.isfinite(float(x)) for x in section[key]):
                    raise ValueError(f'{key} must contain three finite values')
        for h in self.raw['pieces']['heights'].values():
            positive(h, 'piece height')
        positive(self.raw['pieces']['radius'], 'piece radius')
        for v in self.raw['support']['size']:
            positive(v, 'support size')
        for key in ['approach_clearance', 'transfer_clearance', 'place_clearance', 'cartesian_step', 'operator_timeout', 'max_board_tilt']:
            positive(self.raw['motion'][key], key)
        for key in ['velocity_scale', 'acceleration_scale', 'grasp_fraction', 'minimum_cartesian_fraction']:
            v = self.raw['motion'][key]
            if not 0 < v <= 1:
                raise ValueError(f'{key} must be in (0,1]')
        for arm,values in self.raw['motion'].get('home',{}).items():
            if arm not in ['robot1','robot2'] or len(values)!=3 or not all(math.isfinite(float(v)) for v in values):
                raise ValueError('home poses must have three finite joint values per arm')
        candidates=self.raw['motion'].get('grasp_search_fractions',[])
        if not isinstance(candidates,list) or len(candidates)>8 or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or not 0<v<=1 for v in candidates):
            raise ValueError('grasp_search_fractions must contain at most eight fractions in (0,1]')
        for arm, bin in self.raw['capture_bins'].items():
            if not isinstance(bin['slots'], int) or bin['slots'] < 1:
                raise ValueError('capture bin slots must be positive integers')
            if not isinstance(bin.get('columns'),int) or bin['columns'] < 1:
                raise ValueError('bin columns must be a positive integer')
            for k in ['origin', 'step', 'row_step']:
                if len(bin[k]) != 3 or not all(math.isfinite(float(v)) for v in bin[k]):
                    raise ValueError('invalid bin geometry')
        self.T = matrix(b['position'], b['rpy'])
        support = self.raw['support']
        if support['enabled']:
            # World objects do not collide with each other in MoveIt. Reject a board
            # embedded in its supporting platform explicitly (conservative OBB projection).
            inv = np.linalg.inv(matrix(support['position'],support['rpy']))
            corners = np.array([(inv @ self.T @ np.array([x,y,z,1.]))[:3]
                                for x in [-b['length']/2,b['length']/2]
                                for y in [-b['width']/2,b['width']/2] for z in [0.,b['thickness']]])
            low,high = corners.min(0),corners.max(0)
            half = np.array(support['size'])/2
            if np.all(high > -half+1e-6) and np.all(low < half-1e-6):
                raise ValueError('board_intersects_support: adjust the low board pose or support geometry')

    @classmethod
    def load(cls, path):
        with open(path) as stream:
            return cls(yaml.safe_load(stream))

    def world(self, point):
        return (self.T @ np.array([*point, 1.]))[:3]

    def local_square(self, square, height=0.):
        if not isinstance(square, str) or len(square) != 2 or square[0] not in 'abcdefgh' or square[1] not in '12345678':
            raise ValueError('invalid_square: expected a1 through h8')
        b = self.raw['board']
        return np.array([(ord(square[0])-ord('a')-3.5)*b['square_size_x'],
                         (int(square[1])-1-3.5)*b['square_size_y'], b['surface_height'] + height])

    def square(self, square, height=0.):
        return self.world(self.local_square(square, height))

    def piece_height(self, symbol):
        return self.raw['pieces']['heights'][symbol.lower()]

    def grasp(self, symbol):
        return self.piece_height(symbol)*self.raw['motion']['grasp_fraction']

    def home(self,arm):
        return self.raw['motion'].get('home',{}).get(arm,[.09,0.,0.])

    def grasp_fractions(self):
        values=[self.raw['motion']['grasp_fraction'],*self.raw['motion'].get('grasp_search_fractions',[])]
        return list(dict.fromkeys(float(v) for v in values))

    def travel(self, carried_height=0., grasp_fraction=None):
        m = self.raw['motion']
        return max(self.raw['pieces']['heights'].values()) + max(m['transfer_clearance'],m['approach_clearance']) + carried_height*(m['grasp_fraction'] if grasp_fraction is None else grasp_fraction)

    def bin_local(self, arm, slot):
        b = self.raw['capture_bins'][arm]
        if slot >= b['slots']:
            raise ValueError('capture_bin_full')
        return np.array(b['origin']) + (slot%b['columns'])*np.array(b['step']) + (slot//b['columns'])*np.array(b['row_step'])

    def target_in_frame(self, square, frame_T_world, height=0.):
        return (np.linalg.inv(frame_T_world) @ np.array([*self.square(square, height), 1.]))[:3]
```

## Home and calibration

Model home is J1=0 m, J2=+90°, J3=0°. Mechanical model zero remains (0°,0°). J3 is relative to its parent link. The confirmed physical (-90°,0°) pose is the same mechanism configuration as model home; SET_HOME records it as hardware (0°,0°) without motion. Physical dial readings are not model coordinates.

The bridge subtracts 90° once for J2; J3 is unchanged. Direction polarity is applied by firmware pin logic, not by subtracting the home angle again. SET_HOME requires motors disabled. STOP/DISABLE/fault invalidate firmware calibration, so manual confirmation is needed afterward. No encoders or limit switches are present. Merge planar initialization without forcing the full stack's vertical calibration to zero.

## Expanded limits

Original baseline horizontal travel was ±90° for J2/J3. The expanded software model permits J2 ±145° and J3 ±155°. Hardware-relative J2 is -235°..+55°, J3 ±155°. These limits are not physically verified mechanical clearance guarantees.

Before:
```python
LIM = math.pi / 2
# Both horizontal bounds: [-LIM, LIM]
```
After in planar_scara_test/planar_scara_test/cli.py:

```python
J1 = 0.
LIM = math.pi / 2  # Home reference
J2_LIMIT = math.radians(145)
J3_LIMIT = math.radians(155)
```

MoveIt limits must match Xacro and numerical bounds. Merge these keys for both robots; retain J1 vertical settings and acceleration configuration:

```yaml
default_velocity_scaling_factor: 0.2
default_acceleration_scaling_factor: 0.2
joint_limits:
  robot1_joint1:
    has_velocity_limits: true
    max_velocity: 0.1
    has_acceleration_limits: true
    max_acceleration: 0.2
  robot1_joint2:
    has_position_limits: true
    min_position: -2.530727415391778
    max_position: 2.530727415391778
    has_velocity_limits: true
    max_velocity: 1.0
    has_acceleration_limits: true
    max_acceleration: 2.0
  robot1_joint3:
    has_position_limits: true
    min_position: -2.705260340591211
    max_position: 2.705260340591211
    has_velocity_limits: true
    max_velocity: 1.0
    has_acceleration_limits: true
    max_acceleration: 2.0
  robot2_joint1:
    has_velocity_limits: true
    max_velocity: 0.1
    has_acceleration_limits: true
    max_acceleration: 0.2
  robot2_joint2:
    has_position_limits: true
    min_position: -2.530727415391778
    max_position: 2.530727415391778
    has_velocity_limits: true
    max_velocity: 1.0
    has_acceleration_limits: true
    max_acceleration: 2.0
  robot2_joint3:
    has_position_limits: true
    min_position: -2.705260340591211
    max_position: 2.705260340591211
    has_velocity_limits: true
    max_velocity: 1.0
    has_acceleration_limits: true
    max_acceleration: 2.0
```

## Numerical IK and solution selection

The planar CLI is new relative to baseline 7aa8ab2. Intermediate planar development used a 3×3 seed grid over ±90°; the current solver uses a 5×5 grid over the expanded asymmetric-per-joint bounds. It minimizes only world XY error from the actual URDF FK, keeping J1=0. It does not impose the old chess-grasp Z target.

Earlier seed/bound form:
```python
for x in (-LIM, 0, LIM):
    for y in (-LIM, 0, LIM):
        # least_squares(..., bounds=([-LIM,-LIM],[LIM,LIM]))
```

Current solver:

```python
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
```

SciPy least_squares uses bounded optimization with 1e-10 tolerances and 150 evaluations per seed. Residual below 1e-5 m admits a solution; solutions within 1e-4 rad are deduplicated. Each candidate is sorted by Euclidean angular distance from live joint state before collision planning. The first successful MoveIt candidate wins; nearest numerical IK is not guaranteed to be collision-free or globally shortest.

Current selection and planning:

```python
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
```

Copy this package and its NumPy/SciPy dependencies into Jazzy, use the destination URDF FK, and keep full chess grasp IK separate. Reproduced 64/64 coverage describes mathematical endpoint XY solutions only. It does not establish collision-free paths, vertical grasp reach, or physical coverage.

## Planar MoveIt planning and speed

Previously full arm groups could include J1 in planning. Dedicated robot1_planar/robot2_planar groups and two-joint controllers prevent sending J1 in planar trajectories. J1 initializes at zero; the inactive arm must be parked at home and remains in collision checking. Full-axis control must remain available in the Jazzy gameplay launch.

Current SRDF:

```xml
<robot name="dual_chess">
  <group name="robot1">
    <chain base_link="robot1_base_link" tip_link="robot1_tool0" />
  </group>
  <group name="robot1_planar">
    <joint name="robot1_joint2" />
    <joint name="robot1_joint3" />
  </group>
  <group_state name="home" group="robot1">
    <joint name="robot1_joint1" value="0.0" />
    <joint name="robot1_joint2" value="1.5707963267948966" />
    <joint name="robot1_joint3" value="0.0" />
  </group_state>
  <disable_collisions link1="robot1_base_link" link2="robot1_link1" reason="Adjacent" />
  <disable_collisions link1="robot1_link1" link2="robot1_link2" reason="Adjacent" />
  <disable_collisions link1="robot1_link2" link2="robot1_link3" reason="Adjacent" />
  <disable_collisions link1="robot1_link3" link2="robot1_link4" reason="Adjacent" />
  <disable_collisions link1="robot1_link4" link2="robot1_link5" reason="Adjacent" />
  <group name="robot2">
    <chain base_link="robot2_base_link" tip_link="robot2_tool0" />
  </group>
  <group name="robot2_planar">
    <joint name="robot2_joint2" />
    <joint name="robot2_joint3" />
  </group>
  <group_state name="home" group="robot2">
    <joint name="robot2_joint1" value="0.0" />
    <joint name="robot2_joint2" value="1.5707963267948966" />
    <joint name="robot2_joint3" value="0.0" />
  </group_state>
  <disable_collisions link1="robot2_base_link" link2="robot2_link1" reason="Adjacent" />
  <disable_collisions link1="robot2_link1" link2="robot2_link2" reason="Adjacent" />
  <disable_collisions link1="robot2_link2" link2="robot2_link3" reason="Adjacent" />
  <disable_collisions link1="robot2_link3" link2="robot2_link4" reason="Adjacent" />
  <disable_collisions link1="robot2_link4" link2="robot2_link5" reason="Adjacent" />
  <group name="both_arms">
    <group name="robot1" />
    <group name="robot2" />
  </group>
</robot>
```

Current controller configuration:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 100
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    robot1_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    robot2_controller:
      type: joint_trajectory_controller/JointTrajectoryController
robot1_controller:
  ros__parameters:
    joints:
    - robot1_joint1
    - robot1_joint2
    - robot1_joint3
    command_interfaces:
    - position
    state_interfaces:
    - position
    - velocity
    allow_partial_joints_goal: true
robot2_controller:
  ros__parameters:
    joints:
    - robot2_joint1
    - robot2_joint2
    - robot2_joint3
    command_interfaces:
    - position
    state_interfaces:
    - position
    - velocity
    allow_partial_joints_goal: true
```

Request velocity scaling changed from 0.25 to math.radians(30.0), approximately 0.523599. MoveIt scaling is dimensionless: because configured horizontal max_velocity is 1 rad/s, multiplying by this factor targets 0.523599 rad/s = 30°/s. It is not a universal degrees-to-scaling conversion if the destination velocity limits differ. Acceleration scaling stays 0.25 and configured horizontal max_acceleration stays 2 rad/s². Default YAML scaling 0.2 can still affect other callers; this CLI overrides it.

Before:
```python
r.max_velocity_scaling_factor = .25
r.max_acceleration_scaling_factor = .25
```
After:
```python
r.max_velocity_scaling_factor = math.radians(30.0)
r.max_acceleration_scaling_factor = .25
```
The request uses OMPL RRTConnect, 8 seconds allowed planning time, three attempts, named joint constraints and the actual joint-state start state. Collision checking remains enabled. Native RViz controller execution is not proven to route through the custom prepare/start bridge.

## Arduino wiring and conversion

|Signal|Pin|
|---|---|
|J2 / X STEP|D2|
|J2 / X DIR|D5|
|J3 / Y STEP|D3|
|J3 / Y DIR|D6|
|Enable (active LOW)|D8|

UNO + CNC Shield V3 + A4988 + NEMA17. Both joints use nominal 16:1 gearing, 200 motor steps/revolution and full stepping: 200×16=3200 joint steps/revolution; 3200/360=8.8888889 steps/degree. Microstepping is postponed. Step rounding uses half-away-from-zero logic in the bridge, so absolute targets avoid accumulated relative rounding errors.

Firmware loadSegment uses the corrected polarity for **both** motors:
```cpp
digitalWrite(DIR[i], direction[i] < 0 ? HIGH : LOW);
```
Positive software steps therefore drive DIR LOW on both axes. Do not apply another sign inversion during Jazzy integration. Physical direction was reported working previously; this documentation session performed no motor test.

## From MOVE to buffered Timer1 execution

Before buffering, the angle executor accepted MOVE j2 j3 duration_ms and Python waited for DONE per waypoint. Earlier development also contained sequential legacy X/Y relative-degree commands and step-based SEG transport. These protocols are historical and incompatible with the active firmware. AVR scanf float parsing was replaced during development because default AVR sscanf does not support %f.

The old transport implementation, preserved in the external intermediate backup, shows its per-segment command/completion model:

```python
"""Explicit serial transport. DRY_RUN never opens a port."""
import time,re
class SerialInterface:
 def __init__(self,mode='DRY_RUN',port='/dev/ttyACM0',baud=115200,timeout_s=2.,calibrated=False):
  self.mode=mode.upper();self.port=port;self.baud=baud;self.timeout_s=timeout_s;self.serial=None;self.home_confirmed=calibrated
  if self.mode=='HARDWARE':
   # Port opening is permitted before calibration; the daemon gates enable/motion.
   import serial
   self.serial=serial.Serial(port,baudrate=baud,timeout=timeout_s);time.sleep(2.0);self.serial.reset_input_buffer()
   self._command('STATUS',('STATUS',))
 def connect(self): return self.mode=='HARDWARE' and self.serial is not None
 def _command(self,command,accepted):
  if self.mode!='HARDWARE': return {'command':command,'ack':'DRY_RUN','sent':False}
  self.serial.write((command.rstrip()+'\n').encode()); line=self.serial.readline().decode(errors='replace').strip()
  if not any(line.startswith(x) for x in accepted): raise RuntimeError(f'Arduino fault/timeout: {line!r}')
  return {'command':command,'ack':line,'sent':True}
 def status(self):
  if self.mode!='HARDWARE': return {'connected':False,'ack':'DRY_RUN'}
  self.serial.write(b'STATUS\n');line=self.serial.readline().decode(errors='replace').strip()
  if line.startswith('FAULT'): raise RuntimeError(line)
  m=re.fullmatch(r'STATUS J2=(-?\d+) J3=(-?\d+)',line)
  if not m: raise RuntimeError(f'Arduino fault/timeout: {line!r}')
  return {'connected':True,'status':line,'ack':'STATUS','j2_steps':int(m.group(1)),'j3_steps':int(m.group(2))}
 def set_home(self): self.home_confirmed=True;return self._command('SET_HOME',('ACK SET_HOME',))
 def enable(self): return self._command('ENABLE 1',('ACK ENABLE',))
 def disable(self): return self._command('ENABLE 0',('ACK DISABLE',))
 def stop(self): return self._command('ABORT',('ACK ABORT',))
 def send_segment(self,segment):
  if self.mode!='HARDWARE': return {'command':segment,'ack':'DRY_RUN','completion':'DRY_RUN','sent':False}
  self.serial.write((segment+'\n').encode());ack=self.serial.readline().decode(errors='replace').strip()
  if ack.startswith('FAULT'): raise RuntimeError(ack)
  if ack!='ACK SEG': raise RuntimeError(f'Arduino fault/timeout: {ack!r}')
  while True:
   line=self.serial.readline().decode(errors='replace').strip()
   if line=='DONE': return {'command':segment,'ack':'ACK SEG','completion':'DONE','sent':True}
   if line.startswith('FAULT'): raise RuntimeError(line)
 def send_buffered(self,segments):
  """Validate/stream segments without waiting for a per-point motion pause."""
  return [self.send_segment(s) for s in segments]
 def close(self):
  if self.serial is not None:self.serial.close();self.serial=None
```

The active [firmware](src/scara_hardware_bridge/firmware/scara_angle_controller/scara_angle_controller.ino) receives absolute step targets before starting. It stores 128 segments, each int16 x, int16 y, uint16 ms: 6 bytes per segment, 768 bytes buffer. Timer1 is configured at 10 kHz (16 MHz/8/200; OCR1A=199). Each 100 µs tick adds each axis's distance to an accumulator. Crossing segmentTicks emits a step; both axes use the same segment clock. At the segment boundary it loads the next segment inside the ISR, eliminating per-waypoint host latency. Pulse HIGH is held for 4 µs. No serial print occurs inside the ISR.

Current data structure, timer configuration and ISR:

```cpp
#include <Arduino.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ================= HARDWARE =================

const byte STEP[2] = {2, 3};
const byte DIR[2]  = {5, 6};
const byte EN = 8;

const float STEPS_DEG = 3200.0 / 360.0;
const uint32_t MAX_STEP_RATE = 300;

// Timer1: one interrupt every 100 us.
const uint32_t TICKS_PER_MS = 10;

const uint16_t MAX_SEGMENTS = 128;

// ================= TRAJECTORY BUFFER =================

struct Segment {
    int16_t x;
    int16_t y;
    uint16_t ms;
};

Segment segments[MAX_SEGMENTS];

uint16_t expectedCount = 0;
uint16_t loadedCount = 0;

volatile uint16_t activeIndex = 0;

volatile bool running = false;
volatile bool donePending = false;

bool homed = false;
bool enabled = false;

volatile int16_t position[2] = {0, 0};

uint32_t distance[2];
uint32_t accumulator[2];

int8_t direction[2];

uint32_t segmentTicks;
uint32_t elapsedTicks;

char buffer[80];
byte bufferIndex = 0;
bool overflow = false;

// ================= SAFETY =================

void shutdownMotion() {

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

        TIMSK1 &= ~_BV(OCIE1A);

        running = false;
        donePending = false;
    }

    digitalWrite(EN, HIGH);

    digitalWrite(STEP[0], LOW);
    digitalWrite(STEP[1], LOW);

    enabled = false;
    homed = false;

    expectedCount = 0;
    loadedCount = 0;
}

void fault(const char* reason) {

    shutdownMotion();

    Serial.print("FAULT ");
    Serial.println(reason);
}

// ================= TIMER =================

void setupTimer() {

    TCCR1A = 0;
    TCCR1B = 0;

    TCNT1 = 0;

    // 16 MHz / 8 / 200 = 10 kHz
    OCR1A = 199;

    TCCR1B = _BV(WGM12) | _BV(CS11);

    TIMSK1 &= ~_BV(OCIE1A);
}

// Load next segment without stopping motion.

void loadSegment(uint16_t index) {

    Segment &s = segments[index];

    int16_t target[2] = {s.x, s.y};

    segmentTicks = (uint32_t)s.ms * TICKS_PER_MS;

    elapsedTicks = 0;

    for (byte i = 0; i < 2; i++) {

        long delta = (long)target[i] - position[i];

        direction[i] = delta >= 0 ? 1 : -1;

        distance[i] = labs(delta);

        accumulator[i] = 0;

        // Preserve both corrected motor directions.
        digitalWrite(
            DIR[i],
            direction[i] < 0 ? HIGH : LOW
        );
    }
}

// ================= MOTOR EXECUTION =================

ISR(TIMER1_COMPA_vect) {

    if (!running)
        return;

    bool pulse[2] = {false, false};

    for (byte i = 0; i < 2; i++) {

        accumulator[i] += distance[i];

        if (accumulator[i] >= segmentTicks) {

            accumulator[i] -= segmentTicks;

            pulse[i] = true;

            digitalWrite(STEP[i], HIGH);
        }
    }

    if (pulse[0] || pulse[1]) {

        delayMicroseconds(4);

        for (byte i = 0; i < 2; i++) {

            if (pulse[i]) {

                digitalWrite(STEP[i], LOW);

                position[i] += direction[i];
            }
        }
    }

    elapsedTicks++;

    if (elapsedTicks >= segmentTicks) {

        activeIndex++;

        if (activeIndex >= loadedCount) {

            running = false;

            TIMSK1 &= ~_BV(OCIE1A);

            donePending = true;

        } else {

            loadSegment(activeIndex);
        }
    }
}
```

## Serial protocol and validation

|Command|Meaning|Response|
|---|---|---|
|SET_HOME|Record current manually positioned mechanism as zero; requires disabled motors|ACK or FAULT|
|ENABLE|Enable D8 LOW after calibration|ACK or FAULT|
|DISABLE|Stop, disable and invalidate calibration|ACK|
|STOP|Immediate shutdown path; processed while running|ACK|
|STATUS|Liveness confirmation, no position stream|ACK|
|BEGIN n|Declare 1..128 buffered segments|ACK or FAULT|
|SEG x y ms|Append absolute J2/X, J3/Y steps and segment duration|ACK or FAULT|
|RUN|Start only a completely loaded buffer|DONE after completion; FAULT on error|

Startup READY is a reset banner, distinct from ROS execution READY. RUN has no intermediate ACK. All segment acknowledgements occur before physical motion. The 80-byte input buffer rejects overflow. Firmware validates full integer tokens, count, duration 1..60000 ms, calibrated hardware limits and speed relative to preceding target/current step position. The 300 pulses/s cap corresponds to 33.75°/s; the MoveIt target is 30°/s. Acceleration shaping comes from MoveIt trajectory sampling; firmware adds no independent path planning.

Actual validation and command implementation:

```cpp
// ================= VALIDATION =================

bool parseNumber(char* token, long &value) {

    if (!token)
        return false;

    char* end;

    value = strtol(token, &end, 10);

    return end != token && *end == '\0';
}

bool validSegment(long x, long y, long ms) {

    if (ms < 1 || ms > 60000)
        return false;

    // Hardware-relative limits.
    if (x < lround(-235.0 * STEPS_DEG) ||
        x > lround(55.0 * STEPS_DEG))
        return false;

    if (y < lround(-155.0 * STEPS_DEG) ||
        y > lround(155.0 * STEPS_DEG))
        return false;

    long oldX = position[0];
    long oldY = position[1];

    if (loadedCount > 0) {

        oldX = segments[loadedCount - 1].x;
        oldY = segments[loadedCount - 1].y;
    }

    uint32_t dx = labs(x - oldX);
    uint32_t dy = labs(y - oldY);

    if (dx * 1000UL > MAX_STEP_RATE * ms)
        return false;

    if (dy * 1000UL > MAX_STEP_RATE * ms)
        return false;

    return true;
}

// ================= COMMANDS =================

void processCommand(char* command) {

    if (!strcmp(command, "STOP") ||
        !strcmp(command, "DISABLE")) {

        shutdownMotion();

        Serial.println("ACK");

        return;
    }

    if (running) {

        fault("BUSY");

        return;
    }

    if (!strcmp(command, "SET_HOME")) {

        if (enabled) {

            Serial.println("FAULT BUSY");

            return;
        }

        position[0] = 0;
        position[1] = 0;

        expectedCount = 0;
        loadedCount = 0;

        homed = true;

        Serial.println("ACK");

        return;
    }

    if (!strcmp(command, "ENABLE")) {

        if (!homed) {

            Serial.println("FAULT NOT_READY");

            return;
        }

        enabled = true;

        digitalWrite(EN, LOW);

        Serial.println("ACK");

        return;
    }

    if (!strcmp(command, "STATUS")) {

        Serial.println("ACK");

        return;
    }

    if (!homed || !enabled) {

        fault("NOT_READY");

        return;
    }

    char* cmd = strtok(command, " \t");

    if (!cmd)
        return;

    if (!strcmp(cmd, "BEGIN")) {

        long count;

        if (!parseNumber(strtok(NULL, " \t"), count) ||
            strtok(NULL, " \t") ||
            count < 1 || count > MAX_SEGMENTS) {

            fault("BAD_COUNT");

            return;
        }

        expectedCount = count;
        loadedCount = 0;

        Serial.println("ACK");

        return;
    }

    if (!strcmp(cmd, "SEG")) {

        long x, y, ms;

        if (!parseNumber(strtok(NULL, " \t"), x) ||
            !parseNumber(strtok(NULL, " \t"), y) ||
            !parseNumber(strtok(NULL, " \t"), ms) ||
            strtok(NULL, " \t") ||
            expectedCount == 0 ||
            loadedCount >= expectedCount ||
            !validSegment(x, y, ms)) {

            fault("BAD_SEGMENT");

            return;
        }

        segments[loadedCount].x = x;
        segments[loadedCount].y = y;
        segments[loadedCount].ms = ms;

        loadedCount++;

        Serial.println("ACK");

        return;
    }

    if (!strcmp(cmd, "RUN")) {

        if (strtok(NULL, " \t") ||
            expectedCount == 0 ||
            loadedCount != expectedCount) {

            fault("INCOMPLETE_BUFFER");

            return;
        }

        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {

            activeIndex = 0;

            donePending = false;

            loadSegment(0);

            TCNT1 = 0;

            TIFR1 = _BV(OCF1A);

            running = true;

            TIMSK1 |= _BV(OCIE1A);
        }

        return;
    }

    fault("UNKNOWN");
}
```

## ROS-native bridge

Source: [arduino_bridge_node.py](src/scara_hardware_bridge/scara_hardware_bridge/arduino_bridge_node.py), ArduinoBridgeNode. One worker owns one persistent PySerial connection. ROS callbacks submit jobs; they do not create serial connections. Default hardware_enabled is false. Port and baud are ROS parameters. Startup waits for possible UNO reset, clears input, and never calibrates or enables automatically.

|Interface|Type|Meaning|
|---|---|---|
|/robot1/trajectory|trajectory_msgs/JointTrajectory|Immediate approved trajectory|
|/robot1/manual_angle|std_msgs/Float64MultiArray|Absolute hardware-relative J2 degrees, J3 degrees, duration seconds|
|/robot1/prepare_trajectory|trajectory_msgs/JointTrajectory|Prepare complete buffer; frame_id carries execution token|
|/robot1/start_trajectory|std_msgs/String|Start matching prepared token|
|/robot1/execution_status|std_msgs/String|JSON id/state/detail|
|/planar/cancel_execution|std_msgs/String|CLI/GUI cancellation request|
|/arduino/set_home, enable, disable, stop|std_srvs/Trigger|Explicit control services|

The bridge rejects wrong joint names, J1, invalid arrays, nonfinite values, timing errors, >128 segments, start-state mismatch and rate violations before upload. Model J2 degrees minus 90 produces hardware angle; J3 degrees are unchanged. Hardware limits are checked in their own frame. The complete trajectory is submitted under a lock; busy prevents overlapping execution. An execution token identifies a preparation/start pair, but a durable replay history is not implemented.

Current validation/submission and execution methods:

```python
def to_steps(self, angle):
        value = angle * self.STEPS_DEG

        return int(math.copysign(
            math.floor(abs(value) + 0.5),
            value
        ))

    def validate(self, j2, j3, duration):
        if not all(math.isfinite(x)
                   for x in (j2, j3, duration)):
            raise ValueError('Nonfinite value')

        if not -235 <= j2 <= 55:
            raise ValueError('J2 outside hardware limits')

        if not -155 <= j3 <= 155:
            raise ValueError('J3 outside hardware limits')

        if not 0 < duration <= 60:
            raise ValueError('Invalid duration')

    def validate_speed(self, start, target, duration):
        distance = max(
            abs(target[0] - start[0]),
            abs(target[1] - start[1])
        )

        if distance / duration > self.MAX_STEP_RATE:
            raise ValueError('Maximum step rate exceeded')

    # ================= SERIAL =================
```

```python
def submit(self, rows, initial=None, token=None):
        with self.lock:
            if self.busy or self.cancel.is_set():
                raise ValueError('Bridge busy')

            if self.link_fault:
                raise ValueError('Restart bridge required')

            if not self.home or not self.enabled:
                raise ValueError('SET_HOME and ENABLE required')

            current = self.position

            if initial is not None:
                start = tuple(self.to_steps(a) for a in initial)

                if max(
                    abs(start[0] - current[0]),
                    abs(start[1] - current[1])
                ) > 1:
                    raise ValueError('Start position mismatch')

            if len(rows) > 128:
                raise ValueError('Trajectory exceeds 128 segments')

            # Validate ALL segments before sending anything
            for j2, j3, duration in rows:
                self.validate(j2, j3, duration)

                target = (
                    self.to_steps(j2),
                    self.to_steps(j3)
                )

                self.validate_speed(current, target, duration)
                current = target

            if not rows:
                if token:
                    raise ValueError('No motion required')
                self.get_logger().info('No motion required')
                return

            self.busy = True

            if token:
                self.start_event.clear()
                self.set_status(token, "PREPARING")

            self.jobs.put({
                'type': 'motion',
                'rows': rows,
                'token': token
            })

    def manual_cb(self, msg):
```

## Preparation, start and completion

IDLE → PREPARING → READY → RUNNING → DONE. CLI generates a UUID token, copies the planned JointTrajectory, puts the token in header.frame_id on the private preparation topic, and waits for matching READY. Bridge sends BEGIN plus every SEG and waits for ACKs; it waits up to 20 seconds for matching START. CLI obtains MoveIt ExecuteTrajectory acceptance, then publishes the start token. Both run asynchronously; the CLI waits for both successful completion paths. This is approximate synchronization, not a single physical controller authority or hard real-time start.

Current CLI preparation/start sequence:

```python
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
```

Current buffered execution and failure cleanup:

```python
def execute_motion(self, rows, token=None):

        total = sum(row[2] for row in rows)
        target = rows[-1]

        self.get_logger().info(
            f'Buffered trajectory: {len(rows)} segments | '
            f'Target J2={target[0]:.3f}, '
            f'J3={target[1]:.3f} | '
            f'Expected={total:.3f}s'
        )

        try:
            if len(rows) > 128:
                raise ValueError('Trajectory exceeds 128 segments')

            preload_start = time.monotonic()

            self.send(f'BEGIN {len(rows)}')

            for j2, j3, duration in rows:

                if self.cancel.is_set():
                    raise InterruptedError('Motion cancelled')

                x = self.to_steps(j2)
                y = self.to_steps(j3)
                ms = round(duration * 1000)

                command = f'SEG {x} {y} {ms}'

                self.send(command)

            preload_time = time.monotonic() - preload_start

            self.get_logger().info(
                f'BUFFER READY | Load time={preload_time:.3f}s'
            )

            if self.cancel.is_set():
                raise InterruptedError('Motion cancelled')

            if token:
                self.set_status(token, "READY")

                deadline = time.monotonic() + 20.0

                while not self.start_event.wait(0.02):

                    if (
                        self.cancel.is_set()
                        or self.shutdown_event.is_set()
                    ):
                        raise InterruptedError('Motion cancelled')

                    if time.monotonic() >= deadline:
                        raise TimeoutError('START timeout')

                if self.cancel.is_set():
                    raise InterruptedError('Motion cancelled')

                self.set_status(token, "RUNNING")

            started = time.monotonic()

            self.send('RUN', total)

            self.position = (
                self.to_steps(target[0]),
                self.to_steps(target[1])
            )

            elapsed = time.monotonic() - started

            self.set_status(token, "DONE", f"{elapsed:.3f}s")

            self.get_logger().info(
                f'DONE | Expected={total:.3f}s | '
                f'Actual={elapsed:.3f}s | '
                f'Error={elapsed-total:.3f}s'
            )

        except Exception as e:

            self.home = False
            self.enabled = False

            if not isinstance(e, InterruptedError):
                self.link_fault = True

            try:
                self.send('STOP')
            except Exception:
                self.link_fault = True

            self.set_status(token, "FAILED", str(e))

            self.get_logger().error(f'Motion failed: {e}')

        finally:
            with self.lock:
                self.busy = False
```

A serial READY during communication marks reset. DONE confirms pulse execution only. The bridge updates tracked steps after successful completion; it does not publish measured encoder feedback. Faults invalidate home/enable and try STOP; non-cancellation failures latch link_fault requiring restart.

## GUI locking and cancellation

Before coordination, GUI execution could initiate a second serial connection or replay hardware after simulated motion. The removed hardware_daemon.py/hardware_cli.py/serial_interface.py were the socket transport path; scara_sync_controller.ino was obsolete firmware. The active path uses ROS messages and the single worker. Offline scara_dry_run and conversion helpers remain as previews/test utilities, not serial owners.

Current interactive_gui.py Window.run, monitor_motion, cancel and closeEvent:

```python
def run_selected(self,execute):
  if self.n.selected:self.run(['--arm',self.arm.currentText(),*(['--execute'] if execute else []),'square',self.n.selected])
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
```

GUI starts a subprocess, blocks another request while it runs, and uses a Qt timer to monitor completion. CANCEL is republished until the process exits. Closing during execution requests cancellation and ignores the close event. CLI cancellation requests both MoveIt goal cancellation and Arduino STOP. Firmware STOP disables Timer1, sets outputs safe and clears home/enable; position must be re-established manually. Injected tests cover bridge cleanup; they do not prove GUI-to-controller stop latency or MoveIt cancellation result correctness.

## File-by-file Jazzy integration

The following exhaustive map identifies every differing source file. Original paths are under Chess_Robot_M6_Merged_v5/simulation/ROS2/dual_chess_ws/src at 7aa8ab2. Exact component patches supplement the explanations above.
|Current|Original|Status|Purpose and reason|Integration|Dependencies/Jazzy|
|---|---|---|---|---|---|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/__init__.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/engine.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/gaviota.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/pgn.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/polyglot.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/py.typed|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/svg.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/syzygy.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_brain_handover/chess_brain_handover/_vendor/chess/variant.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into chess_brain_handover/chess_brain_handover/_vendor/chess|See chess_brain_handover/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/chess_workcell_description/config/workcell_bench_preview.yaml|chess_workcell_description/config/workcell_bench_preview.yaml|Modified|Limits, measured profile or planning/controller parameters; merge individual keys|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See chess_workcell_description/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/dual_chess_description/urdf/arm/scara_v2.macro.xacro|dual_chess_description/urdf/arm/scara_v2.macro.xacro|Modified|Model transforms, joint conventions and geometry references; preserve full-axis model|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See dual_chess_description/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/dual_chess_moveit_config/config/dual_chess.srdf|dual_chess_moveit_config/config/dual_chess.srdf|Modified|Planar groups and named states; retain full-stack groups|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See dual_chess_moveit_config/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/dual_chess_moveit_config/config/joint_limits.yaml|dual_chess_moveit_config/config/joint_limits.yaml|Modified|Limits, measured profile or planning/controller parameters; merge individual keys|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See dual_chess_moveit_config/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/dual_chess_moveit_config/config/moveit.rviz|dual_chess_moveit_config/config/moveit.rviz|Modified|Package resource, asset or test; preserve runtime resource paths|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See dual_chess_moveit_config/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/dual_chess_moveit_config/config/ros2_controllers.yaml|dual_chess_moveit_config/config/ros2_controllers.yaml|Modified|Limits, measured profile or planning/controller parameters; merge individual keys|Merge exact patch; retain original gameplay, vision, vertical and gripper functionality|See dual_chess_moveit_config/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/launch/planar.launch.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test/launch|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/package.xml|new file|New|ROS dependency declarations|Copy into planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/planar_scara_test/__init__.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test/planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/planar_scara_test/cli.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test/planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/planar_scara_test/demo.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test/planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/planar_scara_test/interactive_gui.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test/planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/resource/planar_scara_test|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into planar_scara_test/resource|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/setup.cfg|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/planar_scara_test/setup.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into planar_scara_test|See planar_scara_test/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/config/hardware.yaml|new file|New|Limits, measured profile or planning/controller parameters; merge individual keys|Copy into scara_hardware_bridge/config|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/firmware/README.md|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into scara_hardware_bridge/firmware|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/firmware/scara_angle_controller/scara_angle_controller.ino|new file|New|Robot1 Timer1 buffered executor; compile and commission separately|Copy into scara_hardware_bridge/firmware/scara_angle_controller|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/package.xml|new file|New|ROS dependency declarations|Copy into scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/resource/scara_hardware_bridge|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into scara_hardware_bridge/resource|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/scara_hardware_bridge/__init__.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/scara_hardware_bridge/arduino_bridge_node.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/scara_hardware_bridge/dry_run.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/scara_hardware_bridge/joint_conversion.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/scara_hardware_bridge/trajectory_bridge.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/setup.cfg|new file|New|Package resource, asset or test; preserve runtime resource paths|Copy into scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/setup.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/test/test_conversion.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/test|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|
|src/scara_hardware_bridge/test/test_execution.py|new file|New|Implementation or launch logic; inspect exact diff before merging|Copy into scara_hardware_bridge/test|See scara_hardware_bridge/package.xml; review rclpy/MoveIt/controller API on Jazzy (untested)|

Copy directly: new planar_scara_test and scara_hardware_bridge packages as isolated optional capabilities, required assets/resources, tests and explicit profile files. Merge: Xacro origins/limits, SRDF named states/groups, MoveIt limits/controllers/OMPL, existing geometry helpers and package dependencies. Modify manually: destination launch composition, actual controller action names, serial device selection, collision contact allowances and safety integration. Review every diff before applying; patch paths reflect baseline/current roots.

Planar-test-only: fixed J1=0, empty-board operation, inactive-arm parking precondition, robot1 hardware / robot2 mock selection, planar GUI/CLI and XY-only targets. The original Jazzy full chess pipeline, vision, chess engine, gripper, vertical-axis trajectories, Robot2 hardware and its existing hardware interfaces must remain intact. Do not globally substitute planar launch for gameplay launch.

Dependencies: ROS 2 Humble on Ubuntu 22.04; MoveIt 2/OMPL, ros2_control controllers, xacro, robot_state_publisher, RViz, NumPy, SciPy, PySerial and Qt bindings. Package manifests are the dependency source. Jazzy may require parameter/schema/API adaptation; no Jazzy build or runtime is claimed.

## Build and operation

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch planar_scara_test planar.launch.py
```

Compile/upload only the authoritative firmware:
```bash
arduino-cli compile --fqbn arduino:avr:uno src/scara_hardware_bridge/firmware/scara_angle_controller
arduino-cli upload --fqbn arduino:avr:uno -p /dev/serial/by-id/usb-Arduino__www.arduino.cc__0043_24238313635351910130-if00 src/scara_hardware_bridge/firmware/scara_angle_controller
```

Dry-run bridge:
```bash
ros2 run scara_hardware_bridge arduino_bridge_node
```
Explicit hardware bridge:
```bash
ros2 run scara_hardware_bridge arduino_bridge_node --ros-args -p hardware_enabled:=true
ros2 service call /arduino/set_home std_srvs/srv/Trigger '{}'
ros2 service call /arduino/enable std_srvs/srv/Trigger '{}'
```
Manual test (issues motion only when explicitly run after calibration):
```bash
ros2 topic pub --once /robot1/manual_angle std_msgs/msg/Float64MultiArray '{data: [-1.0, 1.0, 1.0]}'
ros2 service call /arduino/stop std_srvs/srv/Trigger '{}'
```
For coordinated GUI execution, run the bridge separately and launch the GUI with SCARA_BRIDGE_MODE=HARDWARE in its environment. Verify the actual serial parameter and disabled motor state before confirmation. A physical emergency stop remains independent of ROS STOP.

## Limitations and validation boundaries

Previous verified results: clean seven-package Humble build; UNO firmware compilation 5280 bytes flash, 1234 bytes static SRAM, 814 bytes remaining; mathematical 64/64 XY IK for each arm; eleven in-memory bridge tests passing. This documentation session validates source excerpts and links only.

Unresolved: no firmware host-loss watchdog; buffered execution can continue after USB disconnect. No encoders, automatic homing or limit switches. Physical limits, backlash, lost-step behavior, stack headroom, stop latency and true Cartesian calibration remain unverified. Native RViz hardware routing is not equivalent to the custom CLI coordination path. The mock and physical executors start approximately together; reported simulated state is not physical feedback. Software redesign does not fix electrical USB disconnection.

Supplementary guides: [hardware setup](docs/HARDWARE_SETUP.md), [Jazzy integration](docs/JAZZY_INTEGRATION.md), [system architecture](docs/SYSTEM_ARCHITECTURE.md), [validation](docs/VALIDATION.md), [baseline patches](docs/integration/patches), [destination comparison](docs/integration/DESTINATION_COMPARISON.md).

