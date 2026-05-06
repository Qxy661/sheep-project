# Sheep Project

个人项目经历与无人机自主飞行学习路径。

---

## 项目一览

| 仓库 | 说明 | 技术栈 | 状态 |
|------|------|--------|------|
| [drone-gesture](https://github.com/Qxy661/drone-gesture) | 手势识别控制无人机 | MediaPipe + ROS2 + MAVROS | 完成 |
| [drone-nav](https://github.com/Qxy661/drone-nav) | 自主导航与路径规划 | A*/RRT* + DWA + ROS2 | 完成 |
| [drone-vision](https://github.com/Qxy661/drone-vision) | 视觉目标跟踪 | YOLOv8 + 卡尔曼滤波 + PID | 完成 |
| [drone-landing](https://github.com/Qxy661/drone-landing) | 精准视觉降落 | ArUco + PnP + 级联PID | 完成 |
| [drone-slam](https://github.com/Qxy661/drone-slam) | 自主探索建图 | 占据栅格 + 前沿点探索 + A* | 完成 |

---

## 学习路径

### 第一阶段：计算机视觉基础

- OpenCV 图像处理（色彩空间、形态学、轮廓分析）
- 摄像头标定与畸变校正
- ArUco 标记检测与 PnP 位姿估计
- HSV 颜色检测与目标分割

### 第二阶段：目标检测与跟踪

- MediaPipe Hands 21 关键点手部检测
- YOLOv8 通用目标检测（COCO 80 类）
- 卡尔曼滤波原理（状态估计、预测-更新、协方差传播）
- 多目标跟踪（简化 SORT：贪心匹配 + 生命周期管理）

### 第三阶段：控制理论

- PID 控制器（比例、积分、微分、抗积分饱和）
- 视觉伺服（PBVS：图像误差 -> 速度命令）
- 级联 PID（外环位置->内环速度）
- 低通滤波、死区滤波、EWMA 平滑

### 第四阶段：路径规划

- A* 搜索算法（启发式、8 邻域、对角线剪枝）
- RRT / RRT*（随机采样、渐近最优、重布线）
- DWA 局部避障（速度空间采样、前向模拟、多目标评分）
- 路径平滑（Douglas-Peucker、Bezier 曲线）

### 第五阶段：ROS2 与飞控集成

- ROS2 节点、Topic、Service、Parameter
- MAVROS 协议（setpoint_position、setpoint_velocity、arming、set_mode）
- QoS 配置（BEST_EFFORT vs RELIABLE）
- Launch 文件与参数传递
- ArduCopter 飞控参数配置

### 第六阶段：系统集成

- 多节点协作（识别->跟踪->控制->飞控）
- 状态机设计（IDLE->ARMING->TAKEOFF->HOVERING->LANDING）
- 安全机制（电量监控、连接超时、心跳检测、自动紧急降落）
- 测试策略（unittest、独立测试脚本、test_mode 参数）

---

## 硬件平台

| 组件 | 型号 | 用途 |
|------|------|------|
| 机载计算机 | Jetson Nano 4GB | 运行 ROS2 + 视觉算法 |
| 飞控 | 雷迅 V5+ | ArduCopter 固件 |
| 电调/电机 | 思翼 A8Mini | 一体化动力模块 |
| 摄像头 | RTSP 网络摄像头 | 视觉感知 |
| 串口 | /dev/ttyTHS1:57600 | MAVROS 与飞控通信 |

---

## 代码统计

| 项目 | 源码文件 | 代码行数 | 测试文件 | 测试数 |
|------|---------|---------|---------|--------|
| drone-gesture | 7 | ~1,300 | 5 | 50 |
| drone-nav | 7 | ~1,300 | 4 | 31 |
| drone-vision | 7 | ~1,500 | 5 | 32 |
| drone-landing | 5 | ~1,100 | 4 | 22 |
| drone-slam | 7 | ~1,400 | 3 | 39 |
| **合计** | **33** | **~6,600** | **21** | **174** |

---

## 快速开始

```bash
# 克隆任意项目
git clone https://github.com/Qxy661/drone-gesture.git
cd drone-gesture

# 安装依赖
pip install mediapipe opencv-python numpy

# 编译 (WSL2/Linux)
cd ~/ros2_ws/src
ln -s ~/drone-gesture .
cd ~/ros2_ws
colcon build --packages-select drone_gesture
source install/setup.bash

# 运行测试
python -m unittest discover -s test -p "test_*.py" -v
```

---

## License

MIT
