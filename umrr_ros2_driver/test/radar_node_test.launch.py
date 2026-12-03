# Copyright (c) 2021, s.m.s, smart microwave sensors GmbH, Brunswick, Germany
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
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
from launch.actions import ExecuteProcess, TimerAction

import pytest
import rclpy
import sensor_msgs.msg as sensor_msgs
import umrr_ros2_msgs.msg as umrr_msgs
from ament_index_python import get_package_share_directory
from launch_ros.actions import Node

PACKAGE_NAME = 'umrr_ros2_driver'

EXPECTED_TARGET_FIELDS = [
    'x',
    'y',
    'z',
    'radial_speed',
    'power',
    'rcs',
    'noise',
    'snr',
    'azimuth_angle',
    'elevation_angle',
    'range',
    'variance_range',
    'variance_speed',
    'variance_azimuth_angle',
    'variance_elevation_angle',
    'false_alarm_probability',
    'flags',
    'peak_idx',
]


@pytest.mark.launch_test
def generate_test_description():

    radar__params = os.path.join(
        get_package_share_directory(PACKAGE_NAME), 'param/radar.params.integration_test.yaml')
    radar_node = Node(
        package=PACKAGE_NAME,
        executable='smartmicro_radar_node_exe',
        name='smart_radar',
        parameters=[radar__params]
    )

    set_frequency_sweep_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/set_radar_mode',
            'umrr_ros2_msgs/srv/SetMode',
            '{section_name: auto_interface_0dim, sensor_id: 200, '
            'params: ["frequency_sweep_idx"], values: ["1"], value_types: [3]}'
        ],
        output='screen',
    )

    set_detection_sensitivity_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/set_radar_mode',
            'umrr_ros2_msgs/srv/SetMode',
            '{section_name: auto_interface_0dim, sensor_id: 100, '
            'params: ["detection_sensitivity"], values: ["2"], value_types: [3]}'
        ],
        output='screen'
    )

    get_range_toggle_mode_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/get_radar_mode',
            'umrr_ros2_msgs/srv/GetMode',
            '{section_name: auto_interface_0dim, sensor_id: 300, '
            'params: ["range_toggle_mode"], param_types: [3]}'
        ],
        output='screen',
    )

    get_software_version_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/get_radar_status',
            'umrr_ros2_msgs/srv/GetStatus',
            '{section_name: Status, sensor_id: 400, '
            'statuses: ["sw_version_major", "sw_version_minor"], '
            'status_types: [1, 1]}'
        ],
        output='screen',
    )

    set_configured_slots_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/set_radar_mode',
            'umrr_ros2_msgs/srv/SetMode',
            '{section_name: Parameter_Time_Slot_Configuration, sensor_id: 400, '
            'params: ["configured_slots", "configured_slots"], '
            'values: ["1", "2"], value_types: [1, 1], dim_indices: [0, 2]}'
        ],
        output='screen',
    )

    get_configured_slots_service = ExecuteProcess(
        cmd=[
            'ros2', 'service', 'call',
            '/smart_radar/get_radar_mode',
            'umrr_ros2_msgs/srv/GetMode',
            '{section_name: Parameter_Time_Slot_Configuration, sensor_id: 400, '
            'params: ["configured_slots"], param_types: [1], dim_indices: [2]}'
        ],
        output='screen',
    )

    return (
        launch.LaunchDescription([
            radar_node,
            TimerAction(period=2.0, actions=[set_frequency_sweep_service]),
            TimerAction(period=3.0, actions=[set_detection_sensitivity_service]),
            TimerAction(period=4.0, actions=[get_range_toggle_mode_service]),
            TimerAction(period=5.0, actions=[get_software_version_service]),
            TimerAction(period=6.0, actions=[set_configured_slots_service]),
            TimerAction(period=7.0, actions=[get_configured_slots_service]),
            launch_testing.actions.ReadyToTest(),
        ]),
        {
            'radar_node': radar_node,
        }
    )


class TestSmartNode(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # Initialize the ROS context for the test node
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        # Shutdown the ROS context
        rclpy.shutdown()

    def setUp(self):
        # Create a ROS node for tests
        self.test_node = rclpy.create_node('test_node')

    def tearDown(self):
        self.test_node.destroy_node()

    def test_smart_node_publishes(self):
        # Expect the smartnode to publish strings on 'smart_radar/port_targets_'
        data_rx_s0 = []
        header_rx_s0 = []
        data_rx_s1 = []
        data_rx_s2 = []
        data_rx_s3 = []

        def data_rx_s0_callback(msg):
            data_rx_s0.append(msg)

        def header_rx_s0_callback(msg):
            header_rx_s0.append(msg)

        def data_rx_s1_callback(msg):
            data_rx_s1.append(msg)

        def data_rx_s2_callback(msg):
            data_rx_s2.append(msg)

        def data_rx_s3_callback(msg):
            data_rx_s3.append(msg)

        sub_s0 = self.test_node.create_subscription(
            sensor_msgs.PointCloud2,
            'smart_radar/port_targets_0',
            data_rx_s0_callback,
            10
        )
        sub_header_s0 = self.test_node.create_subscription(
            umrr_msgs.PortTargetHeader,
            'smart_radar/port_targetheader_0',
            header_rx_s0_callback,
            10
        )
        sub_s1 = self.test_node.create_subscription(
            sensor_msgs.PointCloud2,
            'smart_radar/port_targets_3',
            data_rx_s1_callback,
            10
        )
        sub_s2 = self.test_node.create_subscription(
            sensor_msgs.PointCloud2,
            'smart_radar/port_targets_1',
            data_rx_s2_callback,
            10
        )
        sub_s3 = self.test_node.create_subscription(
            sensor_msgs.PointCloud2,
            'smart_radar/port_targets_2',
            data_rx_s3_callback,
            10
        )
        try:
            # Wait until the publisher publishes
            end_time = time.time() + 20

            while time.time() < end_time:
                rclpy.spin_once(self.test_node, timeout_sec=0.1)
                if len(data_rx_s0) > 1:
                    print(f"Data from S0 received at {time.time()}")
                if len(data_rx_s1) > 1:
                    print(f"Data from S1 received at {time.time()}")
                if len(data_rx_s2) > 1:
                    print(f"Data from S2 received at {time.time()}")
                if len(data_rx_s3) > 1:
                    print(f"Data from S3 received at {time.time()}")
            self.assertGreater(len(data_rx_s0), 1)
            self.assertGreater(len(header_rx_s0), 1)
            self.assertGreater(len(data_rx_s1), 1)
            self.assertGreater(len(data_rx_s2), 1)
            self.assertGreater(len(data_rx_s3), 1)

            # Validate that target cloud schema includes all expected fields.
            for msg in (data_rx_s0[-1], data_rx_s1[-1], data_rx_s2[-1], data_rx_s3[-1]):
                field_names = [field.name for field in msg.fields]
                self.assertEqual(field_names, EXPECTED_TARGET_FIELDS)

            # Validate ComTargetList v4.2.0 header metadata for sensor_0.
            header_s0 = header_rx_s0[-1]
            self.assertEqual(header_s0.port_ver_major, 4)
            self.assertEqual(header_s0.port_ver_minor, 2)
            self.assertEqual(header_s0.acquisition_time_stamp_base, 2)

        finally:
            self.test_node.destroy_subscription(sub_s0)
            self.test_node.destroy_subscription(sub_header_s0)
            self.test_node.destroy_subscription(sub_s1)
            self.test_node.destroy_subscription(sub_s2)
            self.test_node.destroy_subscription(sub_s3)
