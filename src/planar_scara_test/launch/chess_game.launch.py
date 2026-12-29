import os
import sys

from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess,
    DeclareLaunchArgument
)

from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)

from ament_index_python.packages import (
    get_package_share_directory
)


def generate_launch_description():

    os.environ["ROS_DOMAIN_ID"] = "42"
    os.environ["SCARA_BRIDGE_MODE"] = "DRY_RUN"
    os.environ["SCARA_IK_MODE"] = "CALIBRATED"
    os.environ["SCARA_FINAL_ANGLE"] = "1"
    os.environ["SCARA_ENABLE_BOTH_Z"] = "1"
    os.environ["SCARA_STRICT_FINAL_ANGLE"] = "0"

    os.environ.pop("SCARA_GEOMETRY_FILE", None)


    planar = get_package_share_directory(
        "planar_scara_test"
    )

    shared_bin_ready = LaunchConfiguration(
        "shared_bin_ready"
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            "shared_bin_ready",
            default_value="false",
            choices=["true", "false"],
            description="Enable commissioned shared capture bin"
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    planar, "launch", "planar.launch.py"
                )
            ),
            launch_arguments={
                "gui": "false",
                "rviz": "true",
                "rviz_config": os.path.join(
                    planar, "rviz", "frame_diagnostics.rviz"
                )
            }.items()
        ),

        ExecuteProcess(
            cmd=[
                sys.executable,
                "-m", "planar_scara_test.frame_diagnostics",
                "--ros-args",
                "-p", "preview_planning:=false"
            ],
            output="screen"
        ),

        ExecuteProcess(
            cmd=[
                "/usr/bin/env",
                "python3",
                "-u",
                "-m",
                "planar_scara_test.chess_game_gui"
            ],
            output="screen",
            additional_env={
                "SCARA_SHARED_BIN_READY": PythonExpression([
                    "'1' if '",
                    shared_bin_ready,
                    "' == 'true' else '0'"
                ]),
                "PYTHONUNBUFFERED": "1"
            },
            name="chess_game_gui"
        )
    ])
