"""Launch the factory world and the RGB-D Spot driver from this checkout."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.webots_launcher import WebotsLauncher


def generate_launch_description():
    here = Path(__file__).resolve().parent
    default_world = here.parent / "build" / "semanticspot_rgbd.wbt"
    webots = WebotsLauncher(world=LaunchConfiguration("world"), ros2_supervisor=True)
    controller = WebotsController(
        robot_name="Spot",
        parameters=[{
            "robot_description": str(here / "semanticspot_rgbd.urdf"),
            "use_sim_time": True,
            "set_robot_state_publisher": False,
        }],
    )
    shutdown = RegisterEventHandler(OnProcessExit(
        target_action=webots, on_exit=[EmitEvent(event=Shutdown(reason="Webots closed"))]
    ))
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=str(default_world)),
        shutdown, webots, webots._supervisor, controller,
    ])
