"""Predict force for the active sensor tool on each dVRK PSM."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from dvrk_force_tools.predict import model_directories
from dvrk_force_tools.tools import ARMS


def start_predictors(context):
    arm = LaunchConfiguration('arm').perform(context)
    arms = ARMS if arm == 'all' else (arm,)
    return [
        ExecuteProcess(
            cmd=[LaunchConfiguration('predictor_python'), '-m', 'dvrk_force_tools.predict',
                 '--arm', psm, '--model-directory', LaunchConfiguration('model_directory')],
            name=f'dvrk_force_predictor_{psm}',
            output='screen',
        )
        for psm in arms
    ]


def generate_launch_description():
    envs = Path.home() / 'Documents/envs'
    local_pythons = (envs / name / 'bin/python' for name in ('torch_stable', 'torch'))
    predictor_python = next((str(path) for path in local_pythons if path.is_file()), sys.executable)
    return LaunchDescription([
        DeclareLaunchArgument('arm', default_value='all', choices=['all', *ARMS],
                              description='Watch all PSMs or limit prediction to one arm.'),
        DeclareLaunchArgument('model_directory', default_value=str(model_directories('')[0]),
                              description='Checkpoint directory. See the README for the default search order.'),
        DeclareLaunchArgument('predictor_python',
                              default_value=predictor_python,
                              description='Python interpreter with PyTorch and access to ROS 2.'),
        OpaqueFunction(function=start_predictors),
    ])
