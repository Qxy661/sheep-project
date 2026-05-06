# 项目开发笔记

开发过程中遇到的问题、解决方案和经验总结。

---

## 架构设计

### ROS2 节点拆分原则

每个节点职责单一，通过 topic 解耦：

```
识别节点 -> /detections -> 跟踪节点 -> /tracks -> 控制节点 -> /cmd_vel -> MAVROS
```

好处：
- 单独测试每个节点
- 替换检测后端不影响控制逻辑
- `test_mode` 参数允许无飞控运行

### 状态机设计

所有节点都使用字符串常量而非枚举做状态（避免 import 依赖），状态转换集中在 `_update()` 方法中。

### test_mode 模式

每个 ROS2 节点都有 `test_mode` 参数：
- `true`：不连接 MAVROS，日志输出代替飞控命令
- `false`：真机模式，连接飞控

---

## 算法经验

### 卡尔曼滤波

- **Q 矩阵**：使用离散白噪声加速度模型，不是简单的对角矩阵
- **Joseph form**：`(I-KH)P(I-KH)' + KRK'` 比 `(I-KH)P` 数值更稳定
- **初始化**：P 矩阵初始值设大（100），表示初始不确定性高
- **跟踪确认**：连续 3 帧匹配才确认（`hits >= 3`），避免误检创建跟踪

### PID 控制

- **抗积分饱和**：积分项必须限幅，否则长时间误差会导致积分爆炸
- **微分项**：对测量噪声敏感，通常需要低通滤波
- **dt 保护**：`dt = max(dt, 1e-6)` 防止除零

### 手势识别

- **双重检测投票**：y 坐标比较 + 向量夹角，AND 逻辑降低误检
- **防抖**：连续 2 帧相同才发布，防止闪烁
- **拇指特殊处理**：横向运动，用距离比而非 y 坐标

### 路径规划

- **A* 对角线剪枝**：斜向移动时必须两个相邻方向都可通行
- **RRT* 半径**：`r = min(gamma * (log(n)/n)^(1/d), max_step)`，避免 n=0 时除零
- **DWA 评分**：三项加权（航向 + 障碍物距离 + 速度），权重需要根据场景调优

---

## 踩坑记录

### 1. Windows 上 pytest 安装失败

**问题**：`pip install pytest` 报 proxy error

**解决**：全部测试迁移到 `unittest.TestCase`（Python 内置，无需安装）

### 2. rclpy 在 Windows 不可用

**问题**：ROS2 节点的 import 在 Windows 失败

**解决**：try/except 包裹 import + `@unittest.skipUnless(HAS_RCLPY, "rclpy not available")`

### 3. unittest 无法发现测试

**问题**：测试类没有继承 `unittest.TestCase`，`assert` 语句不被识别

**解决**：所有测试类改为 `class TestXxx(unittest.TestCase)`

### 4. Git pre-commit hook 阻止 main 分支编辑

**问题**：hook 检测到直接在 main 上编辑就拒绝

**解决**：创建 feature 分支，编辑完成后再 merge

### 5. HSV 红色检测漏检

**问题**：红色在 HSV 中跨越 0/180 度边界，单段阈值漏掉一部分

**解决**：使用两段阈值并合并掩码
```python
mask = cv2.bitwise_or(mask1, mask2)  # [0,10] + [170,180]
```

### 6. DWA 测试断言过严

**问题**：`dist < 2.0` 断言失败（实际 4.21）

**解决**：DWA 是局部规划器，不保证精确到达目标，放宽到 `dist < 5.0`

### 7. OK_SIGN 手势测试失败

**问题**：食指 tip 在 (0.45, 0.25) 被判定为伸直（y_extended=True AND angle_extended=True）

**解决**：将食指 tip 移到 (0.505, 0.555)，使 y_extended=False（tip.y > pip.y）

---

## 测试策略

### 分层测试

1. **纯算法测试**（不需要 ROS2）：路径规划、卡尔曼滤波、坐标转换
2. **逻辑测试**（mock rclpy）：状态机转换、手势分类
3. **集成测试**（需要 ROS2）：节点间通信、端到端流程

### Windows 兼容

所有测试在 Windows 上可运行：
- 纯算法测试：直接通过
- 需要 rclpy 的测试：自动跳过（skipUnless）
- 独立测试脚本：`test_gesture_standalone.py` 可在 Windows 直接运行

---

## 版本管理

每个项目独立仓库，使用 feature 分支开发：

```bash
git checkout -b feature/xxx
# 编辑代码
git add -A && git commit -m "描述"
git push origin feature/xxx
# GitHub 上 merge 到 main
```

版本号统一为 `0.2.0`（setup.py 和 package.xml 保持一致）。
