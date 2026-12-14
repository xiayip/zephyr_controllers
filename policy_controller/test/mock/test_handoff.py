#!/usr/bin/env python3
"""Standalone mock regression. Start an isolated manager and exercise the real chain."""

import os
from pathlib import Path
import secrets
import signal
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

# The first rclpy import can already select the RMW implementation.
if __name__ == '__main__':
    # Private discovery tag prevents contact even with local nodes on the same domain.
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    os.environ.pop('ROS_STATIC_PEERS', None)
    os.environ.update(
        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_DOMAIN_ID=str(30 + secrets.randbelow(70)),
        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/>'
        '</Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery>'
        f'<Tag>policy_{secrets.token_hex(16)}</Tag></Discovery></Domain></CycloneDDS>')

from ament_index_python.packages import get_package_prefix, get_package_share_path
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.duration import Duration
from rclpy.utilities import get_rmw_implementation_identifier
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import xacro

MIT = 'zephyr_arm_mit_controller'
GRIPPER = 'zephyr_arm_gripper_controller'
ADAPTER = 'zephyr_arm_position_adapter'
JTC = 'zephyr_arm_trajectory_controller'
POLICY = 'policy_controller'
FINGER = 'omni_picker_finger_joint'
ARM = [f'joint{i}' for i in range(1, 7)]
MOCK = 'mock_components/GenericSystem'


def check(condition, message):
    if not condition:
        raise RuntimeError(message)


def exercise(node, binaries, arm_file, policy_file):
    positions, status = {}, {}

    def joint_feedback(msg):
        positions.update(zip(msg.name, msg.position))

    def diagnostic(msg):
        for diag in msg.status:
            status.update((item.key, item.value) for item in diag.values)

    def wait(predicate, timeout=3.0):
        deadline = time.monotonic() + timeout
        while not predicate():
            check(time.monotonic() < deadline, f'Timeout: {positions=} {status=}')
            rclpy.spin_once(node, timeout_sec=0.01)

    def drain(duration):
        end = time.monotonic() + duration
        wait(lambda: time.monotonic() >= end)

    def call(name, srv, **kwargs):
        client = node.create_client(srv, '/controller_manager/' + name)
        try:
            check(client.wait_for_service(timeout_sec=10), f'Missing service {name}')
            future = client.call_async(srv.Request(**kwargs))
            wait(future.done, 6)
            return future.result()
        finally:
            node.destroy_client(client)

    def switch(activate, deactivate=()):
        result = call('switch_controller', SwitchController,
                      activate_controllers=list(activate), deactivate_controllers=list(deactivate),
                      strictness=SwitchController.Request.STRICT,
                      timeout=Duration(seconds=3).to_msg())
        check(result.ok, result.message)
        states = {c.name: c for c in call('list_controllers', ListControllers).controller}
        for name in [MIT, ADAPTER, GRIPPER, *activate]:
            check(states[name].state == 'active', f'{name} not active')
        for name in deactivate:
            check(states[name].state == 'inactive', f'{name} did not release its interfaces')
        check(states[GRIPPER].is_chained == (POLICY in activate), 'Wrong gripper owner')
        return states

    hardware = call('list_hardware_components', ListHardwareComponents).component
    check([(h.name, h.plugin_name) for h in hardware] == [('ZephyrArmSystem', MOCK)],
          'Refusing to command anything but the isolated GenericSystem')
    subprocess.run([binaries / 'spawner', 'joint_state_broadcaster', MIT, GRIPPER,
                    ADAPTER, JTC, POLICY, '--inactive', '-p', arm_file, '-p', policy_file],
                   check=True, timeout=30)
    node.create_subscription(JointState, '/joint_states', joint_feedback, qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray, f'/{POLICY}/status', diagnostic, qos_profile_sensor_data)
    chunks = node.create_publisher(JointTrajectory, f'/{POLICY}/action_chunk', 1)
    direct = node.create_publisher(JointState, '/omni_picker/gripper_command', 1)
    switch(['joint_state_broadcaster', MIT, GRIPPER, ADAPTER, JTC])
    wait(lambda: all(j in positions for j in ARM + [FINGER]) and direct.get_subscription_count())
    check(all(abs(positions[j]) < 1e-6 for j in ARM + [FINGER]), f'Unexpected start {positions}')

    states = switch([POLICY], [JTC])
    expected = {f'{ADAPTER}/{j}/{k}' for j in ARM for k in ('position', 'velocity')}
    expected.update(f'{GRIPPER}/{FINGER}/{k}' for k in ('position', 'velocity', 'effort'))
    check(set(states[POLICY].claimed_interfaces) == expected, 'Wrong policy interfaces')
    wait(lambda: status.get('state') == 'WAITING' and chunks.get_subscription_count())

    stop = node.create_client(Trigger, f'/{POLICY}/stop')
    check(stop.wait_for_service(timeout_sec=1), 'Missing stop service')

    # Distinct signed positions make a swapped joint order observable.
    target = [0.04, 0.03, 0.02, -0.025, 0.015, -0.01, 0.25]

    def stream(start, goal):
        # 30 Hz control labels, updated every 50 ms with a 400 ms horizon.
        begin = time.monotonic()
        for _ in range(13):
            msg = JointTrajectory(joint_names=ARM + [FINGER])
            msg.header.stamp = node.get_clock().now().to_msg()
            elapsed = time.monotonic() - begin
            for i in range(13):
                fraction = min(1.0, (elapsed + i / 30) / 0.3)
                action = [a + (b - a) * fraction for a, b in zip(start, goal)]
                msg.points.append(JointTrajectoryPoint(
                    positions=action,
                    time_from_start=Duration(nanoseconds=round(i * 1e9 / 30)).to_msg()))
            chunks.publish(msg)
            drain(0.05)

    def check_held():
        check(all(abs(positions[joint] - value) < 0.002
                  for joint, value in zip(ARM + [FINGER], target)),
              f'Arm/gripper reference mismatch {positions=} {status=}')

    stream([0.] * 7, target)
    check(status.get('state') == 'RUNNING', f'Not running: {status}')
    check_held()
    future = stop.call_async(Trigger.Request())
    wait(future.done)
    check(future.result().success, 'Stop request rejected')
    wait(lambda: status.get('state') == 'STOPPED')
    drain(0.20)  # No command refresh needed after an explicit stop.
    check(status.get('state') == 'STOPPED', 'Stop did not latch')
    check_held()
    switch([JTC], [POLICY])
    check_held()
    print('PASS: normal stop and JTC handover', {j: positions[j] for j in ARM + [FINGER]})
    switch([POLICY], [JTC])
    wait(lambda: status.get('state') == 'WAITING' and status.get('session') == '2')
    stream(target, target)
    check(status.get('state') == 'RUNNING', f'Failed to rearm: {status}')
    wait(lambda: status.get('state') == 'FAULT', timeout=0.5)
    check(status.get('reason') == 'command timeout', f'Unexpected failure: {status}')
    print('Watchdog:', status)
    direct.publish(JointState(name=[FINGER], position=[0.9]))
    stream(target, [0.] * 7)
    check(status.get('state') == 'FAULT', 'Fresh chunks cleared the latched fault')
    check_held()

    switch([JTC], [POLICY])
    drain(0.2)
    check_held()
    direct.publish(JointState(name=[FINGER], position=[0.1]))
    wait(lambda: abs(positions[FINGER] - 0.1) < 0.002)
    print('PASS: JTC -> policy -> watchdog -> JTC, arm/gripper ownership and feedback')


def main():
    check(__name__ == '__main__' and get_rmw_implementation_identifier() == 'rmw_cyclonedds_cpp',
          'CycloneDDS is required for isolated discovery')
    binaries = Path(get_package_prefix('controller_manager')) / 'lib/controller_manager'
    arm_file = get_package_share_path('zephyr_arm_bringup') / 'config/controllers.yaml'
    policy_file = get_package_share_path(POLICY) / 'config/policy_controller.yaml'
    model = get_package_share_path('zephyr_arm_description') / 'urdf/zephyr_arm.urdf.xacro'
    urdf = xacro.process_file(str(model), mappings={'use_mock_hardware': 'true'}).toxml()
    plugins = ET.fromstring(urdf).findall('.//ros2_control/hardware/plugin')
    check([p.text for p in plugins] == [MOCK], 'Unexpected hardware in mock URDF')
    with tempfile.TemporaryDirectory(prefix='policy_mock_') as tmp:
        os.environ['ROS_HOME'] = tmp
        rclpy.init(args=[])
        node = rclpy.create_node('policy_mock')
        try:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_publisher(String, '/robot_description', qos).publish(String(data=urdf))
            with subprocess.Popen([binaries / 'ros2_control_node', '--ros-args',
                                   '--params-file', arm_file, '--params-file', policy_file,
                                   '-r', '~/robot_description:=/robot_description']) as manager:
                try:
                    exercise(node, binaries, arm_file, policy_file)
                finally:
                    manager.send_signal(signal.SIGINT)
                    try:
                        manager.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        manager.kill()
                        manager.wait(timeout=5)
                        raise
                    check(manager.returncode == 0, f'Mock manager exit code {manager.returncode}')
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
