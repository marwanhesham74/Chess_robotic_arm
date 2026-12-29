from setuptools import setup
setup(name='planar_scara_test', version='0.1.0', packages=['planar_scara_test'],
      data_files=[('share/ament_index/resource_index/packages',['resource/planar_scara_test']),('share/planar_scara_test',['package.xml']),('share/planar_scara_test/launch',['launch/planar.launch.py'])],
      install_requires=['setuptools'], zip_safe=True,
      entry_points={'console_scripts':['planar_cli=planar_scara_test.cli:main','planar_demo=planar_scara_test.demo:main','planar_gui=planar_scara_test.interactive_gui:main']})
