from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Get the path to your config file
    rover_bringup_path = get_package_share_directory('rover_bringup')
    zed_config_path = os.path.join(rover_bringup_path, 'config', 'zed2i_outdoors.yaml')

    zed_launch_file = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare('zed_wrapper'), '/launch/zed_camera.launch.py']
        ),
        launch_arguments={
            'camera_model': 'zed2i',
            'ros_params_override_path': zed_config_path,  # Pass your optimized config
        }.items()
    )

    return LaunchDescription([
        zed_launch_file
    ])