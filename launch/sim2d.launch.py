#!/usr/bin/env python3
"""Sobe o simulador 2D com o mapa do labirinto da fase 4."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # Os mapas das fases moram no pacote da fase. Este launch usa o mapa de
    # exemplo do proprio sim2d; para a fase 4, passe o caminho completo:
    #
    #   ros2 launch sim2d sim2d.launch.py \
    #       mapa:=$(ros2 pkg prefix fase4)/share/fase4/maps/cbr2026_fase4.yaml
    maps = os.path.join(get_package_share_directory('sim2d'), 'maps')

    return LaunchDescription([
        DeclareLaunchArgument('mapa', default_value='exemplo.yaml'),
        DeclareLaunchArgument('grafico', default_value='true'),
        # Deriva DESLIGADA por padrao: a primeira coisa que se quer saber e se a
        # missao funciona no caso facil. Ligue-a para descobrir se ela funciona
        # no caso real -- ver o README.
        DeclareLaunchArgument('deriva_por_metro', default_value='0.0'),
        DeclareLaunchArgument('inicio_x', default_value='1.0'),
        DeclareLaunchArgument('inicio_y', default_value='-0.6'),
        DeclareLaunchArgument('semente', default_value='-1'),

        Node(
            package='sim2d', executable='sim2d', output='screen',
            parameters=[{
                'mapa': PathJoinSubstitution([maps, LaunchConfiguration('mapa')]),
                'grafico': LaunchConfiguration('grafico'),
                'deriva_por_metro': LaunchConfiguration('deriva_por_metro'),
                'inicio_x': LaunchConfiguration('inicio_x'),
                'inicio_y': LaunchConfiguration('inicio_y'),
                'semente': LaunchConfiguration('semente'),
            }],
        ),
    ])
