"""Lance turtlesim et les quatre nœuds de la mission."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('mission_sime'), 'config', 'params.yaml')

    noeuds = ['r2d2_master', 'c3po_follower', 'enemy_spawner', 'mission_supervisor']
    return LaunchDescription(
        [Node(package='turtlesim', executable='turtlesim_node', name='turtlesim')]
        + [
            Node(
                package='mission_sime',
                executable=nom,
                name=nom,
                output='screen',
                parameters=[params],
            )
            for nom in noeuds
        ])
