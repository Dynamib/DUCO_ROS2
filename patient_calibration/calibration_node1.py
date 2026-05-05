#!/usr/bin/python3.10
import json
import os
import sys
import threading
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
import tf_transformations

CACHE_DIR = Path.home() / ".cache" / "patient_calibration"
CALIBRATION_FILE = CACHE_DIR / "calibration.json"


class PatientCalibrationNode(Node):
    def __init__(self):
        super().__init__("patient_calibration_node")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        self.base_frame = "base_link"
        self.tool_frame = "link_6"

        self.point_A = None
        self.point_B = None

        # 尝试加载缓存
        if self.load_from_cache():
            self.get_logger().info("已加载缓存标定数据，直接发布 patient_frame")
            self.calculate_and_publish_frame()
        else:
            self.get_logger().info("未找到缓存，进入交互标定流程")
            self.input_thread = threading.Thread(target=self.calibration_routine)
            self.input_thread.daemon = True
            self.input_thread.start()

    def get_current_pose(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.tool_frame,
                now,
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            pos = trans.transform.translation
            return np.array([pos.x, pos.y, pos.z])
        except Exception as e:
            self.get_logger().error(f"获取坐标失败: {str(e)}")
            return None

    def load_from_cache(self):
        """尝试从缓存文件加载标定数据"""
        if "--force" in sys.argv:
            return False
        if not CALIBRATION_FILE.exists():
            return False
        try:
            data = json.loads(CALIBRATION_FILE.read_text())
            self.point_A = np.array(data["point_A"])
            self.point_B = np.array(data["point_B"])
            self.base_frame = data.get("base_frame", "base_link")
            self.tool_frame = data.get("tool_frame", "link_6")
            return True
        except Exception as e:
            self.get_logger().warn(f"缓存文件损坏，将重新标定: {e}")
            return False

    def save_to_cache(self, quat):
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        data = {
            "point_A": self.point_A.tolist(),
            "point_B": self.point_B.tolist(),
            "base_frame": self.base_frame,
            "tool_frame": self.tool_frame,
            "translation": [
                float(self.point_A[0]),
                float(self.point_A[1]),
                float(self.point_A[2]),
            ],
            "rotation": [float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])],
        }
        CALIBRATION_FILE.write_text(json.dumps(data, indent=2))
        self.get_logger().info(f"标定数据已保存到 {CALIBRATION_FILE}")

    def calibration_routine(self):
        print("\n" + "=" * 40)
        print("   患者坐标系标定程序 (垂直地面版)")
        print("=" * 40)
        print(f"基准坐标系: {self.base_frame}")
        print(f"示教末端: {self.tool_frame}")

        while rclpy.ok():
            input("\n👉 步骤 1: 将机器人移至 [原点 A]，按回车记录...")
            self.point_A = self.get_current_pose()
            if self.point_A is not None:
                print(f"✅ 已记录 A 点: {self.point_A}")
                break

        while rclpy.ok():
            input("\n👉 步骤 2: 将机器人沿 [脊柱/身体纵向] 移动一段距离 (确定Y轴)，按回车记录...")
            self.point_B = self.get_current_pose()
            if self.point_B is not None:
                dist = np.linalg.norm(self.point_B - self.point_A)
                if dist < 0.05:
                    print(f"❌ 两点间距太近 ({dist:.3f}m)，请重新移动 B 点！")
                    continue
                print(f"✅ 已记录 B 点: {self.point_B}")
                break

        self.calculate_and_publish_frame()

    def calculate_and_publish_frame(self):
        z_axis = np.array([0.0, 0.0, 1.0])
        vec_AB = self.point_B - self.point_A

        x_axis = np.cross(vec_AB, z_axis)
        x_axis /= np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)

        rot_mat = np.eye(4)
        rot_mat[:3, 0] = x_axis
        rot_mat[:3, 1] = y_axis
        rot_mat[:3, 2] = z_axis
        quat = tf_transformations.quaternion_from_matrix(rot_mat)

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = "patient_frame"

        t.transform.translation.x = self.point_A[0]
        t.transform.translation.y = self.point_A[1]
        t.transform.translation.z = self.point_A[2]

        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_static_broadcaster.sendTransform(t)

        # 如果是交互标定，保存缓存
        if self.input_thread.is_alive() or not CALIBRATION_FILE.exists():
            self.save_to_cache(quat)

        print("\n" + "★" * 25)
        print("🎉 标定成功并已发布静态坐标系！")
        print(f"坐标系名称: patient_frame")
        print(f"Z轴状态: 垂直地面")
        print(f"Y轴状态: 指向示教的 B 点方向")
        print("★" * 25 + "\n")


def main():
    rclpy.init()
    node = PatientCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
