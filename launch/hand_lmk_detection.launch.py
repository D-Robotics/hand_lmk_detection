# Copyright (c) 2024，D-Robotics.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from launch import LaunchDescription
from launch_ros.actions import Node

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    web_smart_topic_arg = DeclareLaunchArgument(
        'smart_topic',
        default_value='/hobot_hand_lmk_detection',
        description='websocket smart topic')

    # fb 回灌图源参数 (CAM_TYPE=fb 时生效), 由上层 launch 透传覆盖
    publish_image_source_arg = DeclareLaunchArgument(
        'publish_image_source', default_value='./config/test1.nv12',
        description='fb image source file')
    publish_image_format_arg = DeclareLaunchArgument(
        'publish_image_format', default_value='nv12',
        description='fb image format')
    publish_output_image_w_arg = DeclareLaunchArgument(
        'publish_output_image_w', default_value='0',
        description='fb output image width')
    publish_output_image_h_arg = DeclareLaunchArgument(
        'publish_output_image_h', default_value='0',
        description='fb output image height')
    usb_video_device_arg = DeclareLaunchArgument(
        'usb_video_device', default_value='/dev/video8',
        description='usb camera device')
    stereo_image_width_arg = DeclareLaunchArgument(
        'stereo_image_width', default_value='1280',
        description='dual mipi stereo camera image width')
    stereo_image_height_arg = DeclareLaunchArgument(
        'stereo_image_height', default_value='720',
        description='dual mipi stereo camera image height')
    stereo_image_framerate_arg = DeclareLaunchArgument(
        'stereo_image_framerate', default_value='30.0',
        description='dual mipi stereo camera framerate')
    stereo_camera_calibration_file_path_arg = DeclareLaunchArgument(
        'stereo_camera_calibration_file_path', default_value='',
        description='dual mipi camera calibration file path')
    stereo_mipi_channel_arg = DeclareLaunchArgument(
        'stereo_mipi_channel', default_value='0',
        description='dual mipi camera left channel (top image)')
    stereo_mipi_channel2_arg = DeclareLaunchArgument(
        'stereo_mipi_channel2', default_value='2',
        description='dual mipi camera right channel (bottom image)')

    mono2d_body_det_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('mono2d_body_detection'),
                'launch/mono2d_body_detection.launch.py')),
        launch_arguments={
            'smart_topic': LaunchConfiguration('smart_topic'),
            'mono2d_body_pub_topic': '/hobot_mono2d_body_detection',
            'publish_image_source': LaunchConfiguration('publish_image_source'),
            'publish_image_format': LaunchConfiguration('publish_image_format'),
            'publish_output_image_w': LaunchConfiguration('publish_output_image_w'),
            'publish_output_image_h': LaunchConfiguration('publish_output_image_h'),
            'usb_video_device': LaunchConfiguration('usb_video_device'),
            'stereo_image_width': LaunchConfiguration('stereo_image_width'),
            'stereo_image_height': LaunchConfiguration('stereo_image_height'),
            'stereo_image_framerate': LaunchConfiguration('stereo_image_framerate'),
            'stereo_camera_calibration_file_path': LaunchConfiguration(
                'stereo_camera_calibration_file_path'),
            'stereo_mipi_channel': LaunchConfiguration('stereo_mipi_channel'),
            'stereo_mipi_channel2': LaunchConfiguration(
                'stereo_mipi_channel2')
        }.items()
    )

    # 人手关键点检测
    hand_lmk_pub_topic_arg = DeclareLaunchArgument(
        'hand_lmk_pub_topic',
        default_value='/hobot_hand_lmk_detection',
        description='hand landmark ai message publish topic')

    hand_lmk_det_node = Node(
        package='hand_lmk_detection',
        executable='hand_lmk_detection',
        output='screen',
        parameters=[
            {"ai_msg_pub_topic_name": LaunchConfiguration(
                'hand_lmk_pub_topic')},
            {"ai_msg_sub_topic_name": "/hobot_mono2d_body_detection"}
        ],
        arguments=['--ros-args', '--log-level', 'warn']
    )

    return LaunchDescription([
        web_smart_topic_arg,
        publish_image_source_arg,
        publish_image_format_arg,
        publish_output_image_w_arg,
        publish_output_image_h_arg,
        usb_video_device_arg,
        stereo_image_width_arg,
        stereo_image_height_arg,
        stereo_image_framerate_arg,
        stereo_camera_calibration_file_path_arg,
        stereo_mipi_channel_arg,
        stereo_mipi_channel2_arg,
        mono2d_body_det_node,
        hand_lmk_pub_topic_arg,
        hand_lmk_det_node
    ])
