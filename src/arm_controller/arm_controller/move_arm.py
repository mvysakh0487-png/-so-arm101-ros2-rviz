import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState


class ArmJointStatePublisher(Node):
    """Publish desired SO-101 joint positions for robot_state_publisher/RViz."""

    JOINT_NAMES = [
        'shoulder_pan',
        'shoulder_lift',
        'elbow_flex',
        'wrist_flex',
        'wrist_roll',
        'gripper',
    ]

    FIXED_POSE = {
        'shoulder_pan': 0.0,
        'shoulder_lift': -0.45,
        'elbow_flex': 0.75,
        'wrist_flex': -0.35,
        'wrist_roll': 0.0,
        'gripper': 0.02,
    }

    PICK_AND_PLACE_WAYPOINTS = [
        {
            'duration': 2.0,
            'positions': {
                'shoulder_pan': 0.0,
                'shoulder_lift': -0.35,
                'elbow_flex': 0.45,
                'wrist_flex': -0.25,
                'wrist_roll': 0.0,
                'gripper': 0.04,
            },
        },
        {
            'duration': 2.0,
            'positions': {
                'shoulder_pan': -0.65,
                'shoulder_lift': -0.8,
                'elbow_flex': 1.1,
                'wrist_flex': -0.45,
                'wrist_roll': 0.0,
                'gripper': 0.04,
            },
        },
        {
            'duration': 1.0,
            'positions': {
                'shoulder_pan': -0.65,
                'shoulder_lift': -0.8,
                'elbow_flex': 1.1,
                'wrist_flex': -0.45,
                'wrist_roll': 0.0,
                'gripper': -0.02,
            },
        },
        {
            'duration': 2.0,
            'positions': {
                'shoulder_pan': 0.65,
                'shoulder_lift': -0.55,
                'elbow_flex': 0.85,
                'wrist_flex': -0.3,
                'wrist_roll': 0.0,
                'gripper': -0.02,
            },
        },
        {
            'duration': 1.0,
            'positions': {
                'shoulder_pan': 0.65,
                'shoulder_lift': -0.55,
                'elbow_flex': 0.85,
                'wrist_flex': -0.3,
                'wrist_roll': 0.0,
                'gripper': 0.04,
            },
        },
    ]

    def __init__(self):
        super().__init__('move_arm')

        self.declare_parameter('mode', 'wave')
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('amplitude', 0.6)
        self.declare_parameter('speed', 1.0)

        self.mode = self.get_parameter('mode').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.amplitude = float(self.get_parameter('amplitude').value)
        self.speed = float(self.get_parameter('speed').value)

        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')

        self.publisher = self.create_publisher(JointState, '/joint_states', 10)
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.publish_rate, self.publish_joint_states)

        self.get_logger().info(
            'Publishing /joint_states in mode "%s" at %.1f Hz for joints: %s'
            % (self.mode, self.publish_rate, ', '.join(self.JOINT_NAMES))
        )

    def publish_joint_states(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9

        if self.mode == 'fixed':
            positions = self.positions_from_map(self.FIXED_POSE)
        elif self.mode == 'pick_place':
            positions = self.pick_and_place_positions(elapsed)
        else:
            positions = self.wave_positions(elapsed)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.JOINT_NAMES
        msg.position = positions

        self.publisher.publish(msg)

    def wave_positions(self, elapsed):
        t = elapsed * self.speed
        a = self.amplitude

        return [
            a * math.sin(t),
            0.7 * a * math.cos(t),
            a * math.cos(t),
            0.5 * a * math.sin(0.5 * t),
            0.8 * a * math.sin(0.7 * t),
            0.03 + 0.03 * math.sin(t),
        ]

    def pick_and_place_positions(self, elapsed):
        total_duration = sum(point['duration'] for point in self.PICK_AND_PLACE_WAYPOINTS)
        sequence_time = elapsed % total_duration
        previous = self.PICK_AND_PLACE_WAYPOINTS[-1]['positions']

        for waypoint in self.PICK_AND_PLACE_WAYPOINTS:
            duration = waypoint['duration']
            if sequence_time <= duration:
                ratio = self.smoothstep(sequence_time / duration)
                return [
                    previous[name] + (waypoint['positions'][name] - previous[name]) * ratio
                    for name in self.JOINT_NAMES
                ]
            sequence_time -= duration
            previous = waypoint['positions']

        return self.positions_from_map(self.PICK_AND_PLACE_WAYPOINTS[-1]['positions'])

    def positions_from_map(self, positions):
        return [positions[name] for name in self.JOINT_NAMES]

    @staticmethod
    def smoothstep(value):
        value = max(0.0, min(1.0, value))
        return value * value * (3.0 - 2.0 * value)


def main(args=None):
    rclpy.init(args=args)
    node = ArmJointStatePublisher()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
