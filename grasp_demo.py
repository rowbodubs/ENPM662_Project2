import argparse
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from gazebo_msgs.srv import SpawnEntity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener, TransformException
from trajectory_msgs.msg import JointTrajectoryPoint


ROOT = Path(__file__).resolve().parent / 'src/project2_base'
ARM = ['ur5_' + name + '_joint' for name in
       ('shoulder_pan', 'shoulder_lift', 'elbow', 'wrist_1', 'wrist_2', 'wrist_3')]
FINGERS = ['left_finger_joint', 'right_finger_joint']
TARGET = 'grasp_test_drone'


def model_position():
    result = subprocess.check_output(['gz', 'model', '-m', TARGET, '-p'],
                                     text=True, timeout=8)
    return np.array([float(value) for value in result.split()[:3]])


def box(link, name, size, pose):
    collision = ET.SubElement(link, 'collision', name=name)
    ET.SubElement(collision, 'pose').text = pose
    ET.SubElement(ET.SubElement(ET.SubElement(collision, 'geometry'), 'box'), 'size').text = size
    return collision


def fixtures():
    stand = ET.fromstring('<sdf version="1.7"><model name="grasp_test_stand"><static>true</static><link name="rails"/></model></sdf>')
    for index, offset in enumerate((-0.095, 0.095)):
        rail = box(stand.find('.//link'), 'rail_' + str(index), '0.07 0.012 0.012',
                   f'0 {offset} 0.662 0 0 0')
        visual = ET.fromstring(ET.tostring(rail))
        visual.tag = 'visual'
        stand.find('.//link').append(visual)
    drone = ET.parse(ROOT / 'models/sjtu_drone_tagged/model.sdf').getroot()
    drone.find('model').set('name', TARGET)
    drone.find('.//static').text = 'false'
    link = drone.find('.//link')
    for collision in link.findall('collision'):
        link.remove(collision)
    box(link, 'test_grasp_plate', '0.125 0.21 0.025', '0 0 0.0125 0 0 0')
    inertial = link.find('inertial')
    inertial.find('mass').text = '0.18'
    inertial.find('pose').text = '0 0 0.0125 0 0 0'
    for name, value in zip(('ixx', 'iyy', 'izz'), (0.000671, 0.000244, 0.000896)):
        inertial.find('inertia/' + name).text = str(value)
    return [('grasp_test_stand', stand, 0.0), (TARGET, drone, 0.67)]


class Demo(Node):
    def __init__(self):
        super().__init__('grasp_demo')
        self.state = {}
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        robot = ET.fromstring(subprocess.check_output(['xacro', str(ROOT / 'urdf/robot.urdf.xacro')]))
        joints = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
        self.chain = []
        child = 'gripper_contact'
        while child != 'base_link':
            joint = joints[child]
            origin = joint.find('origin')
            matrix = np.eye(4)
            if origin is not None:
                matrix[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
                matrix[:3, :3] = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            index = ARM.index(joint.get('name')) if joint.get('name') in ARM else None
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ') if index is not None else None
            self.chain.insert(0, (matrix, index, axis))
            child = joint.find('parent').get('link')
        self.bounds = tuple([float(next(joint for joint in joints.values() if joint.get('name') == name).find('limit').get(key))
                             for name in ARM] for key in ('lower', 'upper'))

    def on_state(self, msg):
        self.state.update(zip(msg.name, msg.position))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future, timeout_sec=60)
        if not future.done():
            raise RuntimeError('Timed out waiting for ROS response')
        return future.result()

    def command(self, controller, joints, values, seconds):
        client = ActionClient(self, FollowJointTrajectory, '/' + controller + '/follow_joint_trajectory')
        try:
            if not client.wait_for_server(timeout_sec=5):
                raise RuntimeError('Inactive controller: ' + controller)
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = joints
            point = JointTrajectoryPoint()
            point.positions = list(map(float, values))
            point.time_from_start.sec = seconds
            goal.trajectory.points = [point]
            handle = self.wait(client.send_goal_async(goal))
            if not handle.accepted:
                raise RuntimeError('Rejected trajectory: ' + controller)
            result = self.wait(handle.get_result_async()).result
            if result.error_code:
                raise RuntimeError(result.error_string or str(result.error_code))
        finally:
            client.destroy()
        self.spin_for(0.3)

    def fingers(self, opening, free=False):
        self.command('gripper_controller', FINGERS, [opening]*2, 1)
        actual = np.array([self.state[name] for name in FINGERS])
        print('Finger positions (m):', actual.round(4), flush=True)
        if free and max(abs(actual - opening)) > 0.002:
            raise RuntimeError('Finger travel outside 2 mm tolerance')

    def pose(self, child):
        end = time.monotonic() + 12
        while time.monotonic() < end:
            self.spin_for(0.1)
            try:
                transform = self.buffer.lookup_transform('base_link', child, Time())
                if child == 'tag36h11:0':
                    age = self.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds
                    if not 0 <= age < 1_000_000_000:
                        continue
                pos = transform.transform.translation
                return np.array([pos.x, pos.y, pos.z])
            except TransformException:
                continue
        raise RuntimeError('Missing fresh pose: ' + child)

    def reach(self, target):
        start = np.array([self.state[name] for name in ARM])
        def residual(angles):
            transform = np.eye(4)
            for matrix, index, axis in self.chain:
                transform = transform @ matrix
                if index is not None:
                    transform[:3, :3] = transform[:3, :3] @ Rotation.from_rotvec(angles[index]*axis).as_matrix()
            return np.r_[transform[:3, 3]-target, 0.3*Rotation.from_matrix(transform[:3, :3]).as_rotvec(), 0.0001*(angles-start)]
        solutions = [least_squares(residual, seed, bounds=self.bounds, max_nfev=350)
                     for seed in (start, np.array([0., -1., 1.5, -1.5, -1.57, 0.]))]
        feasible = [sol.x for sol in solutions if np.linalg.norm(residual(sol.x)[:6]) < 0.003]
        if not feasible:
            raise RuntimeError('No position-and-orientation IK solution for ' + str(target))
        self.command('arm_controller', ARM, min(feasible, key=lambda angles: np.linalg.norm(angles-start)), 4)
        actual = self.pose('gripper_contact')
        print('Contact center (m):', actual.round(4), flush=True)
        if np.linalg.norm(actual-target) > 0.01:
            raise RuntimeError('Contact center missed the target by more than 1 cm')

    def run(self, fingers_only):
        self.fingers(0.035, True)
        self.fingers(0.0, True)
        self.fingers(0.035, True)
        if fingers_only:
            return
        self.command('arm_controller', ARM, [0, -0.25, 0.5, 0, 0, 0], 4)
        spawn = self.create_client(SpawnEntity, '/spawn_entity')
        if not spawn.wait_for_service(timeout_sec=5):
            raise RuntimeError('Gazebo spawn service unavailable')
        for name, xml, height in fixtures():
            request = SpawnEntity.Request()
            request.name, request.xml = name, ET.tostring(xml, encoding='unicode')
            request.initial_pose.position.x, request.initial_pose.position.y = 0.50, 0.16
            request.initial_pose.position.z = height
            request.initial_pose.orientation.w = 1.0
            response = self.wait(spawn.call_async(request))
            if not response.success:
                raise RuntimeError(response.status_message)
        self.spin_for(2)
        tag = self.pose('tag36h11:0')
        initial = model_position()
        if np.linalg.norm(tag - (initial - [0, 0, 0.052])) > 0.015:
            raise RuntimeError('Tag disagrees with target model pose: ' + str(tag))
        grasp = tag + [0, 0, 0.0145]
        self.reach(tag - [0, 0, 0.10])
        self.reach(grasp)
        self.fingers(0.016)
        self.reach(grasp + [0, 0, 0.055])
        self.spin_for(1)
        held = model_position()
        print('Measured lift (m):', (held-initial).round(4), flush=True)
        if held[2]-initial[2] < 0.04 or np.linalg.norm((held-initial)[:2]) > 0.02:
            raise RuntimeError('Target did not remain in the grasp')
        self.fingers(0.035, True)
        self.reach(tag - [0, 0, 0.10])
        self.spin_for(2)
        released = model_position()
        print('Measured release drop (m):', round(held[2]-released[2], 4), flush=True)
        if held[2]-released[2] < 0.035 or abs(released[2]-initial[2]) > 0.015:
            raise RuntimeError('Release onto support unconfirmed')
        print('PASS: detected, approached, grasped, lifted and released test drone', flush=True)


if __name__ == '__main__':
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser()
    parser.add_argument('--fingers-only', action='store_true')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    demo = Demo()
    try:
        demo.run(args.fingers_only)
    finally:
        demo.destroy_node()
        rclpy.shutdown()
