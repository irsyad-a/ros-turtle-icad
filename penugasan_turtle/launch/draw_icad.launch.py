from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
from launch_ros.actions import Node
import os


def generate_launch_description():
    qt_platform_arg = DeclareLaunchArgument(
        'qt_qpa_platform',
        default_value='xcb',
        description='Qt platform for turtlesim (use xcb for X11, wayland for Wayland, offscreen for headless)'
    )

    qt_qpa_platform = LaunchConfiguration('qt_qpa_platform')
    
    # Get current LD_LIBRARY_PATH to pass to nodes
    ld_library_path = os.environ.get('LD_LIBRARY_PATH', '')

    turtlesim = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='sim',
        env={
            'QT_QPA_PLATFORM': qt_qpa_platform,
            'LD_LIBRARY_PATH': ld_library_path
        }
    )

    drawer = Node(
        package='penugasan_turtle',
        executable='draw_icad',
        name='draw_icad'
    )
    
    # Delay the drawer node start to ensure turtlesim is ready
    delayed_drawer = TimerAction(
        period=3.0,
        actions=[drawer]
    )

    return LaunchDescription([
        qt_platform_arg,
        turtlesim,
        delayed_drawer,
    ])
