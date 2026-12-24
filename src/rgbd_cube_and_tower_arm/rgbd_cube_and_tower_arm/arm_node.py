"""单独读取关节反馈。检测线程无需等待关节消息。"""

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from .arm import camera_pose, joint_angles, load_arm


class ArmStateNode(Node):
    def __init__(self, **kwargs):
        super().__init__('rgbd_cube_and_tower_arm_state', **kwargs)
        self.cfg = load_arm(self.declare_parameter('arm_config', '').value)
        self.angles = self.create_publisher(JointState, '/rgbd_cube_and_tower_arm/joint_angles', 1)
        if self.resolve_topic_name(self.cfg.joint_topic) == self.angles.topic_name:
            raise ValueError('关节输入与输出话题必须不同')
        self.pose = None
        if self.cfg.calibrated:
            self.pose = self.create_publisher(
                TransformStamped, '/rgbd_cube_and_tower_arm/camera_transform', 1)
        else:
            self.get_logger().info('连杆尺寸或相机外参尚未填全，仅发布关节角')
        self.create_subscription(JointState, self.cfg.joint_topic, self.receive,
                                 qos_profile_sensor_data)
        self.get_logger().info(f'读取 {self.cfg.joint_topic}，关节顺序 {self.cfg.joint_names}')

    def receive(self, msg):
        try:
            raw = joint_angles(msg.name, msg.position, self.cfg)
        except ValueError as exc:
            self.get_logger().warning(f'跳过关节帧：{exc}', throttle_duration_sec=2.)
            return
        self.angles.publish(JointState(header=msg.header, name=list(self.cfg.joint_names),
                                       position=list(raw)))
        if self.pose is None:
            return
        xyz, xyzw = camera_pose(raw, self.cfg)
        out = TransformStamped(child_frame_id=self.cfg.camera_frame)
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.cfg.base_frame
        t, q = out.transform.translation, out.transform.rotation
        t.x, t.y, t.z = xyz
        q.x, q.y, q.z, q.w = xyzw
        self.pose.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmStateNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
