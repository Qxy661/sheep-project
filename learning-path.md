# 无人机自主飞行学习路径

从零到完整自主飞行系统的详细学习路线。

---

## 1. 基础知识

### 1.1 Python 编程

需要掌握的核心概念：
- 类与面向对象（数据类、继承、枚举）
- 类型提示（`typing` 模块）
- JSON 序列化/反序列化
- 单元测试（`unittest` 框架）

### 1.2 线性代数与几何

- 向量运算（点积、叉积、归一化）
- 矩阵乘法（状态转移、协方差传播）
- 坐标系变换（旋转矩阵、欧拉角）
- 针孔相机模型（投影方程、内参/外参）

### 1.3 控制理论基础

- PID 控制器原理
- 闭环反馈系统
- 积分饱和与抗饱和
- 离散化（连续->离散时间）

---

## 2. 计算机视觉

### 2.1 OpenCV 基础

```
图像读取 -> 色彩空间转换 -> 阈值分割 -> 形态学操作 -> 轮廓分析
```

关键函数：
- `cv2.cvtColor()` — BGR 与 HSV/GRAY 互转
- `cv2.inRange()` — 阈值分割
- `cv2.morphologyEx()` — 开运算/闭运算
- `cv2.findContours()` — 轮廓检测
- `cv2.moments()` — 轮廓矩（重心）

### 2.2 目标检测

| 方法 | 原理 | 优点 | 缺点 |
|------|------|------|------|
| HSV 颜色检测 | 颜色空间阈值 | 简单快速 | 只能检测特定颜色 |
| ArUco 标记 | 二进制编码标记 | 精确、有 ID | 需要预设标记 |
| 模板匹配 | 像素级相似度 | 简单 | 对尺度/旋转敏感 |
| YOLOv8 | 深度学习 | 通用、鲁棒 | 需要 GPU、模型大 |

### 2.3 位姿估计

PnP (Perspective-n-Point) 问题：
- 输入：3D 物体点 + 2D 图像点 + 相机内参
- 输出：6DOF 位姿（3 平移 + 3 旋转）
- OpenCV：`cv2.solvePnP()` + `cv2.solvePnPRefineLM()`

---

## 3. 目标跟踪

### 3.1 卡尔曼滤波

核心思想：用运动模型预测 + 用观测修正

```
状态: x = [位置, 速度]
预测: x- = F*x,  P- = F*P*F' + Q
增益: K = P-*H'*(H*P-*H' + R)^-1
更新: x = x- + K*(z - H*x-)
```

关键概念：
- 状态转移矩阵 F（运动模型）
- 过程噪声 Q（模型不确定性）
- 测量噪声 R（传感器噪声）
- 卡尔曼增益 K（预测 vs 观测的权重）

### 3.2 多目标跟踪

SORT 算法流程：
1. 预测：每个跟踪器 predict
2. 匹配：检测框与跟踪器（距离/IoU 矩阵）
3. 更新：匹配的 update，未匹配的 mark_missed
4. 初始化：未匹配检测 -> 新跟踪器
5. 删除：misses 超阈值 -> 移除

---

## 4. 路径规划

### 4.1 图搜索

A* 算法：
```
f(n) = g(n) + h(n)
g(n) = 起点到 n 的实际代价
h(n) = n 到终点的启发式估计（不能高估）
```

### 4.2 采样规划

RRT (Rapidly-exploring Random Tree)：
- 随机采样 -> 找最近节点 -> 向采样方向扩展
- RRT* 增加重布线，保证渐近最优

### 4.3 局部避障

DWA (Dynamic Window Approach)：
- 在速度空间中采样 (v, omega)
- 前向模拟轨迹
- 评分选择最优（航向 + 障碍物距离 + 速度）

---

## 5. ROS2 开发

### 5.1 节点结构

```python
import rclpy
from rclpy.node import Node

class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        self.declare_parameter('param_name', default_value)
        self.pub = self.create_publisher(MsgType, '/topic', 10)
        self.sub = self.create_subscription(MsgType, '/topic', self.callback, 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

def main():
    rclpy.init()
    node = MyNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
```

### 5.2 MAVROS 接口

| Topic/Service | 用途 |
|---------------|------|
| `/mavros/state` | 飞控状态（连接、解锁、模式） |
| `/mavros/setpoint_position/local` | 位置命令 |
| `/mavros/setpoint_velocity/cmd_vel` | 速度命令 |
| `/mavros/cmd/arming` | 解锁/上锁 |
| `/mavros/set_mode` | 切换飞行模式 |

### 5.3 QoS 配置

- `RELIABLE`：保证送达（命令、状态）
- `BEST_EFFORT`：尽力送达（传感器数据、图像）
- `VOLATILE`：不持久化

---

## 6. 飞控配置 (ArduCopter)

### 关键参数

| 参数 | 值 | 说明 |
|------|-----|------|
| `SERIAL1_PROTOCOL` | 2 | MAVLink2 |
| `SERIAL1_BAUD` | 57600 | 串口波特率 |
| `EK3_ENABLE` | 1 | 启用 EKF3 |
| `COMPASS_ENABLE` | 1 | 启用罗盘 |

### 飞行模式

| 模式 | 说明 |
|------|------|
| `STABILIZE` | 手动稳定 |
| `GUIDED` | 指令控制（ROS2 主要使用） |
| `LAND` | 自动降落 |
| `RTL` | 返航 |
| `AUTO` | 自动航点任务 |

---

## 7. 调试技巧

### 7.1 日志

```python
self.get_logger().info('消息')
self.get_logger().warn('警告')
self.get_logger().error('错误')
self.get_logger().info('节流消息', throttle_duration_sec=1.0)
```

### 7.2 Topic 监控

```bash
ros2 topic list              # 列出所有 topic
ros2 topic echo /topic_name  # 查看消息内容
ros2 topic hz /topic_name    # 查看发布频率
ros2 node info /node_name    # 查看节点的 pub/sub
```

### 7.3 参数管理

```bash
ros2 param list /node_name           # 列出参数
ros2 param get /node_name param_name # 获取参数值
ros2 param set /node_name param_name value  # 设置参数
```

---

## 8. 下一步方向

- SLAM（同时定位与建图）
- 激光雷达避障
- 多机协作
- 深度强化学习控制
- 仿真环境（Gazebo / AirSim）
