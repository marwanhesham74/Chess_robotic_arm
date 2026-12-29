from scara_hardware_bridge.joint_conversion import HardwareConfig,JointConverter
def test_home_zero():
 c=HardwareConfig(joints={},robots={});assert JointConverter(c,'robot1').target(90,0)['absolute_steps']=={'j2':0,'j3':0}
def test_relative():
 c=HardwareConfig(joints={},robots={});x=JointConverter(c,'robot1');assert x.target(91,0)['relative_steps']['j2']==9;assert x.target(90,0)['relative_steps']['j2']==-9
