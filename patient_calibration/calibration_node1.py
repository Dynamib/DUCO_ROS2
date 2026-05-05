#!/usr/bin/python3.10
import rclpy
from rclpy.node import Node
import numpy as np
import threading
import tf2_ros
from tf2_ros import StaticTransformBroadcaster, Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
import tf_transformations

class PatientCalibrationNode(Node):
    def __init__(self):
        super().__init__('patient_calibration_node')
        
        # 1. 初始化 TF 监听器
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 2. 初始化静态坐标发布器
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)

        # === 坐标系名称设置 (根据你的 view_frames 结果) ===
        self.base_frame = 'base_link' 
        self.tool_frame = 'link_6'    # 已修改为 link_6
        # ============================================

        self.point_A = None
        self.point_B = None

        # 启动键盘监听线程
        self.input_thread = threading.Thread(target=self.calibration_routine)
        self.input_thread.daemon = True # 随主线程退出
        self.input_thread.start()

    def get_current_pose(self):
        """获取当前 link_6 相对于 base_link 的位置"""
        try:
            # 等待 1 秒确保能取到最新的 TF
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform(
                self.base_frame, 
                self.tool_frame, 
                now, 
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            pos = trans.transform.translation
            return np.array([pos.x, pos.y, pos.z])
        except Exception as e:
            self.get_logger().error(f"获取坐标失败: {str(e)}")
            return None

    def calibration_routine(self):
        print("\n" + "="*40)
        print("   患者坐标系标定程序 (垂直地面版)")
        print("="*40)
        print(f"基准坐标系: {self.base_frame}")
        print(f"示教末端: {self.tool_frame}")
        
        # 采集 A 点
        while rclpy.ok():
            input("\n👉 步骤 1: 将机器人移至 [原点 A]，按回车记录...")
            self.point_A = self.get_current_pose()
            if self.point_A is not None:
                print(f"✅ 已记录 A 点: {self.point_A}")
                break

        # 采集 B 点
        while rclpy.ok():
            input("\n👉 步骤 2: 将机器人沿 [脊柱/身体纵向] 移动一段距离 (确定Y轴)，按回车记录...")
            self.point_B = self.get_current_pose()
            if self.point_B is not None:
                # 计算距离防止重合
                dist = np.linalg.norm(self.point_B - self.point_A)
                if dist < 0.05: # 至少移动 5 厘米
                    print(f"❌ 两点间距太近 ({dist:.3f}m)，请重新移动 B 点！")
                    continue
                print(f"✅ 已记录 B 点: {self.point_B}")
                break

        self.calculate_and_publish_frame()

    def calculate_and_publish_frame(self):
        # --- 核心数学逻辑：强制垂直地面 ---
        
        # 1. 强制 Z 轴指向正上方 (基于 base_link)
        z_axis = np.array([0.0, 0.0, 1.0])

        # 2. 计算示教方向向量 (A -> B)
        vec_AB = self.point_B - self.point_A
        
        # 3. 计算 X 轴 (通过 Y 向量与 Z 轴的叉乘)
        # 这会产生一个垂直于“AB向量与垂直线所构成平面”的横向向量
        x_axis = np.cross(vec_AB, z_axis)
        x_axis /= np.linalg.norm(x_axis)

        # 4. 重新计算精确的 Y 轴 (Z 轴 叉乘 X 轴)
        # 这确保了 Y 轴在水平面上，且与 X、Z 互相垂直
        y_axis = np.cross(z_axis, x_axis)

        # 5. 构建旋转矩阵并转为四元数
        rot_mat = np.eye(4)
        rot_mat[:3, 0] = x_axis
        rot_mat[:3, 1] = y_axis
        rot_mat[:3, 2] = z_axis
        quat = tf_transformations.quaternion_from_matrix(rot_mat)

        # 6. 构造并发布静态 TF
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.base_frame
        t.child_frame_id = 'patient_frame'
        
        t.transform.translation.x = self.point_A[0]
        t.transform.translation.y = self.point_A[1]
        t.transform.translation.z = self.point_A[2]
        
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]

        self.tf_static_broadcaster.sendTransform(t)
        
        print("\n" + "★"*25)
        print("🎉 标定成功并已发布静态坐标系！")
        print(f"坐标系名称: patient_frame")
        print(f"Z轴状态: 垂直地面")
        print(f"Y轴状态: 指向示教的 B 点方向")
        print("★"*25 + "\n")
        print("提示: 现在可以在 RViz 中添加 TF 显示，查看 'patient_frame'。")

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

if __name__ == '__main__':
    main()