# 患者坐标系标定与艾灸路径执行系统

基于 ROS 2 Humble + MoveIt 2 的 Duco GCR-910 协作机械臂控制包，用于中医艾灸理疗的自动化路径规划与执行。

## 系统架构

```
calibration_node1.py    →  标定患者坐标系 (patient_frame)
path_teaching_node.py   →  经络路径采样与样条插值
moxibustion_action_server.py →  MoveIt 2 笛卡尔路径规划与机械臂执行
```

## 依赖

- ROS 2 Humble
- MoveIt 2 + ros2_control
- Duco GCR5-910 驱动 (`duco_ros_driver`, `duco_gcr5_910_moveit_config`)
- Python 3.10（注意：ROS Humble 不兼容 Python 3.13）
- `numpy`, `scipy`, `tf_transformations`, `transforms3d`

## 使用流程

### 1. 启动机械臂驱动

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_control_ws/install/setup.bash
ros2 launch duco_gcr5_910_moveit_config demo.launch.py
```

### 2. 标定患者坐标系

移动机械臂到两个参考点，建立患者坐标系（Y 轴沿脊柱方向，Z 轴垂直地面）：

```bash
/usr/bin/python3.10 patient_calibration/calibration_node1.py
```

- 点 A（原点）→ 贴靠患者身体参考点
- 点 B → 沿脊柱方向移动一段距离

标定完成后发布 `patient_frame` 静态 TF。

### 3. 采集经络路径

依次示教三个经络点，自动生成三次样条插值路径（50 个点）：

```bash
/usr/bin/python3.10 patient_calibration/path_teaching_node.py
```

- 点 C（起点）→ 经络起始位置
- 点 D（中间点）→ 控制曲线弯曲方向
- 点 E（终点）→ 经络结束位置

路径保存至 `/tmp/moxibustion_path.npy`。

### 4. 启动艾灸执行服务

```bash
ros2 run patient_calibration moxibustion_server
```

### 5. 发送执行指令

```bash
ros2 action send_goal /moxibustion_task patient_calibration/action/Moxibustion \
  "{repeat_times: 10, speed_scale: 0.2}"
```

- `repeat_times` — 往返循环次数（C→E 去程 + E→C 回程）
- `speed_scale` — 速度系数（0.05~1.0），越慢越稳定

## Action 接口

**Goal:**
```yaml
int32 repeat_times    # 往返次数
float64 speed_scale   # 速度缩放 (0.05~1.0)
```

**Result:**
```yaml
bool success          # 是否完成
string message        # 状态说明
```

## 编译

```bash
cd ~/ros2_control_ws
source /opt/ros/humble/setup.bash
PYTHON_EXECUTABLE=/usr/bin/python3.10 \
/usr/bin/python3.10 -m colcon build --packages-select patient_calibration \
  --cmake-args -DPYTHON_EXECUTABLE=/usr/bin/python3.10 -DPython3_EXECUTABLE=/usr/bin/python3.10
```

## 已知问题

- **Python 版本**：必须使用 Python 3.10，shebang 已硬编码为 `/usr/bin/python3.10`
- **VM 挂起**：挂起恢复后 ros2_control 硬件通信会中断，需重启 `demo.launch.py`
- **VM 挂起后内存状态**：之前标定的 `patient_frame` 会丢失，需重新标定和采集路径
- **姿态约束**：工具始终指向垂直向下（base_link -Z 方向），适用于背部艾灸
