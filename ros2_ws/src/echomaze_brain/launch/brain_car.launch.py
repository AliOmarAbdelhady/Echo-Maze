"""Car (real hardware) launch for the EchoMaze brain (R6, 2026-11-20).

The sim stack passes ``maze_metadata`` (which carries ``cell_pitch = 0.365``); the car has no
metadata file, and the brain's distance rules (travel ruler, pose-ambiguous band, fold offsets,
world-coordinate exports) must NEVER run on the 0.35 m inner size - the audit measured a 4.1 %
ruler error when they did. This launch pins both numbers explicitly:

    cell_pitch_m = 0.365   # centre-to-centre (0.35 inner + 0.015 wall)
    cell_inner_m = 0.35

Stage 6 of hardware/BRINGUP.md is the canonical invocation. ``maze_rows``/``maze_cols`` must
match the physical maze; the start cell and heading are the PLACE ROBOT values.

Owner decision 2026-12-09: with ``state_file`` set, the brain saves the maze (rows, cols, cell size)
and the car's last pose there and restores them on restart - the saved maze and pose win over the
size/start arguments, which only seed the very first run. ``auto_resume`` re-arms and continues a
mission by itself after a link drop (never after an E-STOP).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("maze_rows", default_value="4", description="physical maze rows"),
        DeclareLaunchArgument("maze_cols", default_value="4", description="physical maze cols"),
        DeclareLaunchArgument("cell_pitch_m", default_value="0.365",
                              description="centre-to-centre cell pitch in metres (inner + wall)"),
        DeclareLaunchArgument("cell_inner_m", default_value="0.35",
                              description="free cell interior in metres"),
        DeclareLaunchArgument("start_row", default_value="0", description="PLACE ROBOT row"),
        DeclareLaunchArgument("start_col", default_value="0", description="PLACE ROBOT col"),
        DeclareLaunchArgument("start_heading", default_value="0",
                              description="PLACE ROBOT heading: 0=N 1=E 2=S 3=W"),
        DeclareLaunchArgument("state_file", default_value="",
                              description="saved maze + last pose (JSON); empty = nothing saved"),
        DeclareLaunchArgument("auto_resume", default_value="true",
                              description="re-arm and continue the mission after a link drop"),
        Node(
            package="echomaze_brain",
            executable="brain_node",
            name="echomaze_brain_node",
            output="screen",
            parameters=[{
                "maze_height": LaunchConfiguration("maze_rows"),
                "maze_width": LaunchConfiguration("maze_cols"),
                "cell_pitch_m": LaunchConfiguration("cell_pitch_m"),
                "cell_inner_m": LaunchConfiguration("cell_inner_m"),
                "start_row": LaunchConfiguration("start_row"),
                "start_col": LaunchConfiguration("start_col"),
                "start_heading": LaunchConfiguration("start_heading"),
                "state_file": LaunchConfiguration("state_file"),
                "auto_resume": ParameterValue(LaunchConfiguration("auto_resume"), value_type=bool),
            }],
        ),
    ])
