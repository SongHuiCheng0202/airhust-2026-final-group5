# AirHust 2026 梯队任务 · 第五关（综合任务）

> 队伍 group5 · 四人协作
> 场地 17 m × 8 m：起飞区 → 避障区 → 穿门/穿环区 → 视觉识别区
> 柱子、门与门型、方环、二维码内容、三张图片顺序**每次启动随机生成**

---

## 一、项目简介

第五关要求把一个完整任务串起来：**起飞 → 避障穿越 → 穿门或穿环 → 视觉识别 → 降落到正确目标**。

难点不在单个算法，而在三点：

1. **场地随机** —— 写死坐标必然失效，所有决策必须基于实时感知；
2. **多模块并行** —— 避障、点云、视觉同时工作，必须有统一的控制出口；
3. **联调** —— 三套代码用不同语言（C++ / Python）写，靠 ROS 话题解耦。

我们的设计原则是：**能力分散、控制集中**。
每个方向各自输出"信息或建议"，只有主控节点拥有 `setpoint` 发布权。

---

## 二、团队分工

| 成员 | 方向 | 主要负责 | 代码位置 |
|---|---|---|---|
| 徐婧 | 视觉 | 二维码解码、目标图片分类、视觉伺服降落、主控状态机 | `src/airhust_complete_mission/mission/` |
| 刘静茹 | 避障 | 人工势场法（APF）建模与参数整定、局部避让指令 | `src/avoid_pkg/` |
| 张雨轩 | 避障 | 障碍感知与安全距离判断、避障流程集成与调试 | `src/avoid_pkg/` |
| 胡勋泽 | 点云 | 点云预处理、门/方环检测、几何目标输出 | `src/pcl_gate_pkg/` |

四个方向在总分中权重相当：

- 避障 50 分 + 穿门/穿环 60 分 = **110 分**（依赖避障与点云两个方向）
- 视觉 50 分（二维码 10 + 降落 40）
- 起飞 30 分虽由主控执行，但依赖三个模块的数据就绪判断

**没有任一个方向，任务都无法完整跑通。**

---

## 三、各方向任务与进度

> 图例：✅ 已完成　🟡 进行中　⬜ 未开始

### 3.1 视觉（徐婧）

| 项 | 状态 |
|---|---|
| 从 ROS 图像话题取流（`CvBridge`，`bgr8`） | ✅ |
| 二维码解码（多码→单码回退 + 多帧投票） | ✅ |
| 三张目标图片分类（3 类 YOLO） | 🟡 模型已训好，类别间仍有混淆 |
| 视觉伺服降落（像素偏差闭环 → `AUTO.LAND`） | 🟡 代码就绪，待联调 |
| 主控状态机（起飞→通道→识别→降落） | ✅ |

**方法要点**

- 二维码：`--psm` 无关，用 `cv2.QRCodeDetector`，停留 3 秒采 6 次投票；
- 图片分类：**合成即标注** —— 用 `models/pad_*/materials/textures/*.png` 贴到随机灰底，
  粘贴位置即 bbox，再用 albumentations 做旋转/透视/亮度/噪声增强（bbox 联动），
  `yolo11n` 40 轮微调；
- 判据：只接受距画面中心 < 140 px 的框（排除邻近目标误检），各类取中位数得分，
  最高者需领先次高 ≥ 8 分，否则拒识。

  ### 视觉模型

- 结构：YOLO11n，3 类（doubao / qianwen / pangu）
- 训练数据：600 张合成图，由 `scripts/make_pad_dataset.py` 生成（贴图即标注）
- 训练命令：`yolo detect train model=yolo11n.pt data=~/pad_dataset/data.yaml epochs=40 imgsz=416`
- **权重下载**：[Releases · v1.0-model](https://github.com/SongHuiCheng0202/airhust-2026-final-group5/releases/tag/v1.0-model)
- 放到本地后：`roslaunch vision_pkg vision.launch weights:=/abs/path/best.pt`

### 3.2 避障 · 势场法（刘静茹、张雨轩）

| 项 | 状态 |
|---|---|
| APF 引力/斥力模型（分段斥力） | 🟡 |
| 与 `/cloud_registered` 点云接通、最近障碍搜索 | 🟡 |
| 参数整定（`k_a`、`R_out`、`R_in`、`p_R`、`p_r`、`v_max`） | ⬜ |
| 输出 `/avoid/offset` 供主控叠加 | ⬜ |

**方法要点**

- 引力 `F_att = k_a · (目标 − 当前)`，与位置误差成正比；
- 斥力分三段：`ρ > R_out` 不作用；`R_in < ρ ≤ R_out` 温和推离；`ρ ≤ R_in` 强斥力；
- 只取**最近障碍**，避免多目标矢量互相抵消；
- 合成合力后转成速度上限内的期望速度（`type_mask` 使用速度字段）。

### 3.3 避障 · 感知与集成

| 项 | 状态 |
|---|---|
| 障碍感知与安全距离判定 | 🟡 |
| 避障阶段的状态切换条件（进入/退出避障区） | ⬜ |
| 碰撞检测与应急降级（卡住时回退） | ⬜ |
| 避障模块联调与参数回归测试 | ⬜ |

**方法要点**

- 以 `x` 坐标推进作为"是否穿越避障区"的判据；
- 与势场法模块共用一个包，通过内部函数调用或话题协作；
- 负责记录每次 test 的碰撞次数，用于回归对比。

### 3.4 点云（胡勋泽）

| 项 | 状态 |
|---|---|
| 点云话题接入与格式转换（`PointCloud2` → PCL） | 🟡 |
| 竖直平面提取（门框/方环） | 🟡 |
| 门型判别（左/中/右通道）与环心估计 | ⬜ |
| 输出 `/gate/center`、`/gate/width` | ⬜ |

**方法要点**

- 门与方环都是**竖直结构**，下视相机无法观测，必须用点云；
- 思路：体素降采样 → 平面分割（RANSAC）→ 竖直平面聚类 → 求"空洞"中心与宽度；
- 输出目标点供主控在穿门/穿环阶段直接使用。

---

## 四、系统架构
      ┌──────────────────────────┐
      │  主控 mission（徐婧）      │──► /mavros/setpoint_raw/local
      └────┬──────────┬──────────┘        （唯一控制出口，20 Hz）
 /vision/*  │   /gate/* │  /avoid/*
    ┌──────┴───┐ ┌─────┴──────┐ ┌────────┴───────┐
    │ 视觉节点  │ │ 点云节点    │ │ 避障节点        │
    │ (Python) │ │ (C++/PCL)  │ │ (C++/APF)      │
    └──────────┘ └────────────┘ └────────────────┘

    
**为什么控制集中**：多个节点同时发 `setpoint` 会让飞机抽风；
能力节点只发"建议"，主控做仲裁与降级。

### 接口约定

| 话题 | 类型 | 发布者 | 订阅者 | 频率 |
|---|---|---|---|---|
| `/mavros/setpoint_raw/local` | `PositionTarget` | 主控 | PX4 | 20 Hz |
| `/mavros/state` | `mavros_msgs/State` | MAVROS | 全体 | 1 Hz |
| `/mavros/local_position/odom` | `nav_msgs/Odometry` | MAVROS | 全体 | 50 Hz |
| `/usb_cam/image_raw` | `sensor_msgs/Image` | 相机 | 视觉 | 30 Hz |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | 建图节点 | 点云/避障 | 10 Hz |
| `/vision/qr` | `std_msgs/String` | 视觉 | 主控 | 2 Hz |
| `/gate/center` | `geometry_msgs/PoseStamped` | 点云 | 主控 | 10 Hz |
| `/avoid/offset` | `geometry_msgs/Vector3` | 避障 | 主控 | 10 Hz |

**三条铁律**

1. 只有主控发 `setpoint`；
2. 坐标统一用 `odom`（相对出生点），`frame_id="map"`；
3. 所有消息填 `stamp`，主控按 1 秒超时降级。

---

## 五、运行方式

### 编译

```bash
git clone https://github.com/SongHuiCheng0202/airhust-2026-final-group5.git
cd airhust-2026-final-group5

source /opt/ros/noetic/setup.zsh
catkin_make

# 每次新终端
source devel/setup.zsh
export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:$HOME/PX4-Autopilot:$HOME/PX4-Autopilot/Tools/sitl_gazebo
