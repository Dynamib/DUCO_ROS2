import rclpy
from rclpy.node import Node
import numpy as np
from tf2_ros import StaticTransformBroadcaster
from geometry_msgs.msg import TransformStamped, Point
import tf_transformations # 需要安装：sudo apt install ros-<distro>-tf-transformations

class PatientCalibrationNode(Node):
    def __init__(self):
        super().__init__('patient_calibration_node')
        # 创建静态坐标发布器
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        
        # 模拟获取到的两个示教点（实际应用中这里应通过订阅机器人末端位姿获取）
        # A点是原点，B点在脊柱方向上
        self.point_A = np.array([0.5, 0.1, 0.2]) # 示例值
        self.point_B = np.array([0.5, 0.4, 0.2]) # 示例值

        self.calculate_and_publish_frame()

    def calculate_and_publish_frame(self):
        # 1. 计算 Y 轴 (从 A 指向 B)
        direction = self.point_B - self.point_A
        y_axis = direction / np.linalg.norm(direction)

        # 2. 确定临时 Z 轴（假设大致向上）
        z_temp = np.array([0, 0, 1])

        # 3. 计算 X 轴 (Y 叉乘 Z)
        x_axis = np.cross(y_axis, z_temp)
        x_axis /= np.linalg.norm(x_axis)

        # 4. 计算精确的 Z 轴 (X 叉乘 Y)
        z_axis = np.cross(x_axis, y_axis)

        # 5. 构造 3x3 旋转矩阵
        rotation_matrix = np.eye(4)
        rotation_matrix[:3, 0] = x_axis
        rotation_matrix[:3, 1] = y_axis
        rotation_matrix[:3, 2] = z_axis

        # 6. 转换为四元数 (ROS2 TF 使用四元数表示旋转)
        quat = tf_transformations.quaternion_from_matrix(rotation_matrix)

        # 7. 组装并发布 TF 变换
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'      # 父坐标系
        t.child_frame_id = 'patient_frame'   # 子坐标系
        
        # 设置平移（原点即 A 点）
        t.transform.translation.x = self.point_A[0]
        t.transform.translation.y = self.point_A[1]
        t.transform.translation.z = self.point_A[2]
        
        # 设置旋转
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_static_broadcaster.sendTransform(t)
        self.get_logger().info('Patient frame has been broadcasted!')

def main():
    rclpy.init()
    node = PatientCalibrationNode()
    rclpy.spin(node)
    rclpy.shutdown()