from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
import os

from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
  pkg_dir = get_package_share_directory('kinematic_simulator_withramp')
  params_file = os.path.join(pkg_dir, 'config', 'params.yaml')
  rviz = os.path.join(pkg_dir, 'config', 'visualization.rviz')
  controller = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'ros2', 'run', 'kinematic_simulator_noramp', 'velocity_teleop'],
        output='screen'
    )
    
  return LaunchDescription([  
      Node(  
          package='kinematic_simulator_withramp',  
          executable='simulator_node',  
          name='simulator_node',  
          parameters=[params_file],  
          output='screen',
          arguments=['--ros-args', '--log-level', 'info']  
      ),
      
      Node(
      package='rviz2',
      executable='rviz2',
      name='rviz2',
      arguments=['-d',rviz],
      output='screen'
      ),
      controller
      
      
  ])

