from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    goal_x = LaunchConfiguration("goal_x")
    goal_y = LaunchConfiguration("goal_y")
    goal_yaw = LaunchConfiguration("goal_yaw")
    tb3_model = LaunchConfiguration("tb3_model")

    declare_args = [
        DeclareLaunchArgument("goal_x", default_value="2.0"),
        DeclareLaunchArgument("goal_y", default_value="0.0"),
        DeclareLaunchArgument("goal_yaw", default_value="0.0"),
        DeclareLaunchArgument("tb3_model", default_value="burger"),
    ]

    # Ensure TurtleBot3 model is set for turtlebot3_gazebo launches
    set_model_env = SetEnvironmentVariable(name="TURTLEBOT3_MODEL", value=tb3_model)

    tb3_gazebo_share = get_package_share_directory("turtlebot3_gazebo")
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gazebo_share, "launch", "turtlebot3_world.launch.py")
        )
    )

    controller_pkg_share = get_package_share_directory("tb3_lqr_controller")

    controller_node = Node(
        package="tb3_lqr_controller",
        executable="lqr_controller",
        name="tb3_lqr_controller",
        output="screen",
        parameters=[
            os.path.join(controller_pkg_share, "config", "lqr_params.yaml"),
            {
                "goal_x": goal_x,
                "goal_y": goal_y,
                "goal_yaw": goal_yaw,
                "use_sim_time": True,
            },
        ],
    )

    return LaunchDescription(declare_args + [set_model_env, gazebo_launch, controller_node])
