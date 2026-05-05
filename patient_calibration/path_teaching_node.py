#!/usr/bin/python3.10
import rclpy
from rclpy.node import Node
import numpy as np
import threading
from scipy.interpolate import CubicSpline  # 样条插值库

import tf2_ros
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
from tf2_geometry_msgs import do_transform_point
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped,PointStamped

class PathTeachingNode(Node):
    def __init__(self):
        super().__init__('path_teaching_node')
        
        # 1. TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 坐标系配置
        self.base_frame = 'base_link'
        self.patient_frame = 'patient_frame'
        self.tool_frame = 'link_6'

        # 存储在 patient_frame 下的局部坐标点
        self.local_points = [] 

        # 启动交互线程
        self.thread = threading.Thread(target=self.main_loop)
        self.thread.daemon = True
        self.thread.start()

        # 在 __init__ 中添加发布器
        self.path_pub = self.create_publisher(Path, 'planned_moxibustion_path', 10)

        # 1. 在 __init__ 结尾添加
        self.saved_path_msg = None
        self.timer = self.create_timer(1.0, self.timer_callback)

    def get_tool_pose_in_patient_frame(self):
        """核心：获取当前末端相对于患者坐标系的局部坐标"""
        try:
            # 查找 link_6 相对于 patient_frame 的变换
            # 注意：这里直接查 link_6 在 patient_frame 下的坐标，TF 会自动帮你做矩阵运算
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.patient_frame, 
                self.tool_frame, 
                now, 
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            p = trans.transform.translation
            return np.array([p.x, p.y, p.z])
        except Exception as e:
            self.get_logger().error(f"TF 转换失败: {str(e)}")
            return None

    def main_loop(self):
        print("\n" + "="*40)
        print("   经络采样与路径生成程序 (分段测试版)")
        print("="*40)
        print(f"依赖坐标系: {self.patient_frame} (请确保标定节点已启动)")

        # 采样 C, D, E 三点
        for label in ['C (起点)', 'D (中间点)', 'E (终点)']:
            input(f"\n👉 请将机器人移动到经络的 [{label}]，按回车记录...")
            point = self.get_tool_pose_in_patient_frame()
            if point is not None:
                self.local_points.append(point)
                print(f"✅ 已记录 {label} 在患者坐标系下的局部位置: {point}")
            else:
                print("❌ 记录失败，请检查 TF 树中是否存在 patient_frame！")
                return

        # 生成插值路径
        self.generate_and_preview_path()

    def timer_callback(self):
        """定时重发函数，确保路径在 RViz 中持久显示"""
        if self.saved_path_msg is not None:
            # 更新时间戳防止消息过期
            self.saved_path_msg.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.saved_path_msg)

    def generate_and_preview_path(self):
        print("\n--- 正在计算三次样条插值路径 ---")
        pts = np.array(self.local_points)
        
        # 使用参数 t (0, 1, 2) 作为插值基准，处理 3D 曲线
        t = np.array([0, 1, 2]) 
        cs_x = CubicSpline(t, pts[:, 0])
        cs_y = CubicSpline(t, pts[:, 1])
        cs_z = CubicSpline(t, pts[:, 2])

        # 生成 50 个高精度路径点
        t_new = np.linspace(0, 2, 50)
        path_x = cs_x(t_new)
        path_y = cs_y(t_new)
        path_z = cs_z(t_new)
        
        path_in_patient = np.vstack((path_x, path_y, path_z)).T

        # --- 新增：发布 Path 消息用于 RViz 显示 ---
        ros_path = Path()
        ros_path.header.frame_id = self.patient_frame
        ros_path.header.stamp = self.get_clock().now().to_msg()

        for pt in path_in_patient:
            pose = PoseStamped()
            pose.header.frame_id = self.patient_frame
            pose.pose.position.x = pt[0]
            pose.pose.position.y = pt[1]
            pose.pose.position.z = pt[2]
            # 姿态暂时设为恒定值
            pose.pose.orientation.w = 1.0
            ros_path.poses.append(pose)
        self.saved_path_msg = ros_path # 存入缓存
        self.path_pub.publish(ros_path)
        print("✨ 路径已发送至话题: /planned_moxibustion_path，请在 RViz 中查看。")

        print(f"🎉 成功生成路径！包含 {len(path_in_patient)} 个点。")
        
        # 演示：将第一个点转回 base_link 看看坐标（模拟执行逻辑）
        self.demonstrate_conversion(path_in_patient[0])
        # 将生成的 50 个点保存到本地文件
        np.save('/tmp/moxibustion_path.npy', path_in_patient)
        print("💾 路径数据已保存至 /tmp/moxibustion_path.npy")

    def demonstrate_conversion(self, local_pt):
        """演示如何将局部规划点转回机器人基座坐标系，并锁定姿态"""
        try:
            # 1. 查找当前的变换
            trans = self.tf_buffer.lookup_transform(
                self.base_frame, 
                self.patient_frame, 
                rclpy.time.Time()
            )
            
            # 2. 位置转换
            p = PointStamped()
            p.point.x, p.point.y, p.point.z = local_pt[0], local_pt[1], local_pt[2]
            p_in_base = do_transform_point(p, trans)
            
            print("\n" + "*"*30)
            print("🚀 执行器预检 (针对路径起点):")
            print(f"患者系局部坐标: {local_pt}")
            print(f"转换后基座坐标: [{p_in_base.point.x:.3f}, {p_in_base.point.y:.3f}, {p_in_base.point.z:.3f}]")
            print("强制姿态控制: link_6 旋转将设为 [固定值] 以保持垂直地面")
            print("*"*30 + "\n")
            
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

if __name__ == '__main__':
    main()