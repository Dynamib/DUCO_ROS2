#!/usr/bin/python3.10
import pathlib
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PointStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from scipy.interpolate import CubicSpline
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point

CACHE_DIR = pathlib.Path.home() / ".cache" / "patient_calibration"
DEFAULT_PATH_FILE = CACHE_DIR / "default_path.npy"


class PathTeachingNode(Node):
    def __init__(self):
        super().__init__("path_teaching_node")

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.base_frame = "base_link"
        self.patient_frame = "patient_frame"
        self.tool_frame = "link_6"

        self.local_points = []
        self.saved_path_msg = None

        self.path_pub = self.create_publisher(Path, "planned_moxibustion_path", 10)
        self.timer = self.create_timer(1.0, self.timer_callback)

        # 尝试加载缓存路径
        if self.load_from_cache():
            self.get_logger().info(f"已加载缓存路径 ({len(self.local_points)} 个原始点)")
            self.generate_and_preview_path()
        else:
            self.get_logger().info("未找到缓存路径，进入交互采集流程")
            self.thread = threading.Thread(target=self.main_loop)
            self.thread.daemon = True
            self.thread.start()

    def get_tool_pose_in_patient_frame(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.patient_frame,
                self.tool_frame,
                now,
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
            p = trans.transform.translation
            return np.array([p.x, p.y, p.z])
        except Exception as e:
            self.get_logger().error(f"TF 转换失败: {str(e)}")
            return None

    def load_from_cache(self):
        if not DEFAULT_PATH_FILE.exists():
            return False
        try:
            # 加载插值后的路径点（50个点），取首尾和中间作为 C/D/E
            path = np.load(str(DEFAULT_PATH_FILE))
            if len(path) < 3:
                return False
            self.local_points = [path[0], path[len(path) // 2], path[-1]]
            return True
        except Exception as e:
            self.get_logger().warn(f"缓存路径加载失败: {e}")
            return False

    def main_loop(self):
        print("\n" + "=" * 40)
        print("   经络采样与路径生成程序")
        print("=" * 40)
        print(f"依赖坐标系: {self.patient_frame} (请确保标定节点已启动)")

        for label in ["C (起点)", "D (中间点)", "E (终点)"]:
            input(f"\n👉 请将机器人移动到经络的 [{label}]，按回车记录...")
            point = self.get_tool_pose_in_patient_frame()
            if point is not None:
                self.local_points.append(point)
                print(f"✅ 已记录 {label} 在患者坐标系下的局部位置: {point}")
            else:
                print("❌ 记录失败，请检查 TF 树中是否存在 patient_frame！")
                return

        self.generate_and_preview_path()

    def timer_callback(self):
        if self.saved_path_msg is not None:
            self.saved_path_msg.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.saved_path_msg)

    def generate_and_preview_path(self):
        pts = np.array(self.local_points)

        t = np.array([0, 1, 2])
        cs_x = CubicSpline(t, pts[:, 0])
        cs_y = CubicSpline(t, pts[:, 1])
        cs_z = CubicSpline(t, pts[:, 2])

        t_new = np.linspace(0, 2, 50)
        path_x = cs_x(t_new)
        path_y = cs_y(t_new)
        path_z = cs_z(t_new)
        path_in_patient = np.vstack((path_x, path_y, path_z)).T

        ros_path = Path()
        ros_path.header.frame_id = self.patient_frame
        ros_path.header.stamp = self.get_clock().now().to_msg()

        for pt in path_in_patient:
            pose = PoseStamped()
            pose.header.frame_id = self.patient_frame
            pose.pose.position.x = pt[0]
            pose.pose.position.y = pt[1]
            pose.pose.position.z = pt[2]
            pose.pose.orientation.w = 1.0
            ros_path.poses.append(pose)

        self.saved_path_msg = ros_path
        self.path_pub.publish(ros_path)
        print(f"✨ 路径已发送至话题: /planned_moxibustion_path ({len(path_in_patient)} 个点)")

        # 保存到缓存目录
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        np.save(str(DEFAULT_PATH_FILE), path_in_patient)
        self.get_logger().info(f"路径已保存到 {DEFAULT_PATH_FILE}")

        self.demonstrate_conversion(path_in_patient[0])

    def demonstrate_conversion(self, local_pt):
        try:
            trans = self.tf_buffer.lookup_transform(
                self.base_frame, self.patient_frame, rclpy.time.Time()
            )
            p = PointStamped()
            p.point.x, p.point.y, p.point.z = local_pt[0], local_pt[1], local_pt[2]
            p_in_base = do_transform_point(p, trans)

            print("\n" + "*" * 30)
            print("🚀 执行器预检 (针对路径起点):")
            print(f"患者系局部坐标: {local_pt}")
            print(f"转换后基座坐标: [{p_in_base.point.x:.3f}, {p_in_base.point.y:.3f}, {p_in_base.point.z:.3f}]")
            print("*" * 30 + "\n")
        except Exception as e:
            print(f"转换演示失败: {e}")


def main():
    rclpy.init()
    node = PathTeachingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
