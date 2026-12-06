# AirHust 2026 梯队任务 · 第五关（综合任务）说明文档

> 队伍：group5 · 四人协作
> 场地：17 m × 8 m（起飞区 → 避障区 → 穿门/穿环区 → 视觉识别区）
> 每次启动随机生成：柱子位置、门的位置与门型、方环位置、二维码内容、三张图片摆放顺序

---

## 一、任务与难点

第五关要求串起完整链路：**起飞 → 穿越避障区 → 穿门或穿环 → 二维码解码 → 识别并降落到正确图片**。

我们认为真正的难点不是单个算法，而是三点：

1. **场地随机**——写死坐标必然失效，所有决策必须基于实时感知；
2. **多模块并行**——避障、点云、视觉同时工作，必须有统一的控制出口；
3. **跨语言联调**——C++（避障/点云）与 Python（视觉）混合，只能靠 ROS 话题解耦。

> 其实实际任务中最难的是穿环模块，因为其他部分或多或少都可以沿用第三四关的代码，而穿环部分需要我们自己摸索，所以一直在碰壁（悲伤）

设计原则：**能力分散、控制集中**。各方向只输出"信息或建议"，**只有主控节点拥有 setpoint 发布权**。

---

## 二、团队分工

| 成员 | 方向 | 主要产出 | 代码位置 |
|---|---|---|---|
| 徐婧 | 视觉 + 主控 | 二维码解码、三图分类（YOLO）、视觉伺服、9 阶段状态机 | `src/vision_pkg/`、`src/mission_pkg/` |
| 张雨轩 | 避障（APF） | 人工势场法建模、目标距离衰减、切向力、输出 `/avoid/offset` | `branch: feature/avoid_pkg` |
| 刘静茹 | 避障（VFH） | 极坐标直方图法、扇区膨胀与 valley 选择、参数整定与联调 | `src/avoid_pkg_vfh/` |
| 胡勋泽 | 点云 | 点云预处理流水线、方环检测、几何目标输出 | `src/pointcloud_hu/` |

> 说明：本队避障方向有**两套独立实现**（APF 与 VFH），用于对比不同算法的鲁棒性；
> 主控可按参数切换使用哪一路输出。

+ 我们队伍有两名强大有力的避障队友，故各显神通运用了不同的避障算法，实际效果平分秋色^^
+ 很厉害吧~
---

## 三、各方向实现

### 3.1 视觉（徐婧）——`src/vision_pkg/`

**职责**：只做识别，不做控制。订阅 `/usb_cam/image_raw`、`/mission/phase`，发布 `/vision/qr`、`/vision/pad`。

| 环节 | 做法 |
|---|---|
| 取流 | `CvBridge.imgmsg_to_cv2(msg, "bgr8")`，`queue_size=1` 保证永远处理最新帧 |
| 二维码 | `cv2.QRCodeDetector`，先 `detectAndDecodeMulti` 再回退单码；停留 3 秒采样约 6 次，**投票取多数** |
| 三图分类 | **3 类 YOLO（yolo11n）**，类别 `doubao / qianwen / pangu`，输出类别 + bbox |
| 判据 | 只接受**距画面中心 < 140 px** 的检测框（排除邻近目标误检）；各类取中位数得分；最高者需领先次高 ≥ 8 分，否则**拒识** |
| 频率 | 2 Hz（识别耗时不进控制回路） |

+ 其实在一开始，我发挥了（并不）强大的想象力，使用了ORB和AKAZE的特征匹配方法来识别图像。因为我想着是静态的二维图像，而且只是匹配不是识别，似乎不需要用到
深度学习这么高级的算法。但是实操调参后发现千文和盘古的图标识别非常不理想，因为太简单了所以特征点特别少，只有十几个。然后我又问了聪明的ai，他让我改用
模板匹配cv2.matchTemplate()，尝试后发现也不太行，三个图像一个都识别不出来。最后还是灰溜溜回到了YOLO。。。。TT

+ 聪明的ai还教我使用了视觉伺服，在降落的时候通过视觉识别当前位置和目标之间的距离。但实际上还是存在可观误差，可能是我参数没设好吧。

**训练数据：合成即标注**

- 用仿真模型自带的贴图 `models/pad_*/materials/textures/*.png` 作为模板；
- 贴到随机灰底上，**粘贴位置即 bbox**，无需手工标注；
- 用 `albumentations`（旋转 / 透视 / 亮度 / 噪声 / 模糊）做增强，**bbox 联动**；
- 600 张合成图，`yolo11n` 微调 40 轮、`imgsz=416`。

**已知不足**：三个 logo 外形相近，个别类别仍会混淆；因此引入"中心先验 + 多帧中位数 + 一致性推断"三重兜底。

---

### 3.2 主控（徐婧）——`src/mission_pkg/`

**职责**：唯一 setpoint 发布者（20 Hz），状态机 + 目标仲裁 + 降级。

**9 阶段状态机**

| 阶段 | phase | 完成条件 |
|---|---|---|
| 1 起飞 | `TAKEOFF` | 到 1.2 m 并稳定 |
| 2 避障穿越 | `AVOID` | 8 个航点依次到达 |
| 3 取环心 | `RING` | 收到合法环心（含 10 s 超时降级） |
| 4 到环前点 | `RING` | 到达 `环心 x − 1.3 m` |
| 5 穿到环后点 | `RING` | 到达 `环心 x + 1.2 m`，或 `x` 越过环心平面 |
| 6 二维码 | `QR` | 解出合法字符串 |
| 7 扫描三块板 | `VISION` | 三个位置各采 8 票并结算 |
| 8 飞目标板 | `VISION` | 到达所选图片坐标 |
| 9 降落 | `LAND` | `AUTO.LAND` 后高度 < 0.15 m |

// 现在有时仍然存在穿环失败的情况，可能后续还会改动

**关键技术点**

1. **唯一控制出口**：`type_mask = 3064`（位置 + yaw），`stamp` 用 `ros::Time::now()`，20 Hz 满足 PX4 500 ms 心跳；
2. **phase 驱动**：向 `/mission/phase` 发布 `TAKEOFF / AVOID / RING / QR / VISION / LAND`，各前端只在对应阶段工作，避免互相干扰；
3. **穿环三点法**：不追求"飞到环心"（易撞框），而是**环前点 → 环后点**直线穿过，判据为"x 越过环心平面"；
4. **一致性推断**：三块板互斥，识别出两类即可推出第三类位置；
5. **超时降级**：每个输入（避障偏移 0.5 s、环心 1 s、视觉 2 s）都有超时与降级策略，任一队友节点掉线不会卡死整机。

**一些修正与优化**  
> 我想表述为**问题 + 解答**的体系~  
1.  Q: 原有的代码使用位置控制，然而位置控制常常飞过头（原因是只发点位，飞到点的时候，我们的速度不一定为零，就要反复折返）  
    A：我使用了我第二关设计的速度函数，该速度函数使用三次曲线拟合，（这不是简单的速度函数！我们里面通过求导等操作实际上可以做到限制加速度的作用！emm,这里第二关我写了一个说明文档，还有手绘解析）  
      + 在第二关的速度函数的文档，我提出了一个想法：末端加上一个线性修正项来保证末端速度不会过慢，可以正确到达目标点（否则可能一进errormax就直接停止了，飞不到目标点位，这一关尤其体现在视觉的二维码等飞不到点）。这里我实施了，效果还不错~
      + 但是，这里还是有飞过头的现象，我想主要原因是避障的切向力会直接把飞机甩飞出去。
2.  Q: 坐标系太乱！事实上，我们有3个坐标系：gazebo的世界系，px4使用的odom和飞机实际起飞使用的takeoff。怎么办呢？
    A：全部显性采用takeoff系处理，然后在实现上转为飞控能听懂的odom。点云odom -> takeoff，主控函数内部odom，外部接受takeoff，避障接受takeoff，并转换为odom处理（实际上是主播真的不懂避障^-^）（注意：这里odom和takeoff是不同的坐标系！飞机刚开始的位置不一定是odom原点，但是一定是takeoff原点！）
3. 其它的修正：
    1. 所有判断标准加了持续1s的判断，然后避障加了超时处理，并增大了避障的errormax。
    2. mission case bug,相对路径问题,模型坐标问题
    3. ++++++......
---

### 3.3 避障 A：人工势场法（APF）（张雨轩）——`feature/avoid_pkg`

| 项 | 内容 |
|---|---|
| 输入 | `/cloud_registered`（点云）、`/mavros/local_position/odom`、`/mission/phase` |
| 输出 | `/avoid/offset`（`geometry_msgs/Vector3`，单位 m，仅 xy） |
| 算法 | 引力 `F_att = k_att·(目标−当前)`；斥力分段；切向力破除局部极小；合力限幅后低通滤波 |
| 参数 | `k_att=1.0`、`k_rep=10`、`k_tan=3`、`max_force=2.0`、`filter_alpha=0.3` |
| 改进点 | 斥力乘"目标距离衰减因子"，解决**目标点附近斥力过大导致到不了**的经典问题 |

---

### 3.4 避障 B：极坐标直方图法（VFH）（刘静茹）——`src/avoid_pkg_vfh`

| 项 | 内容 |
|---|---|
| 输入 | `/pipeline_denoised`（点云）、`/mavros/local_position/odom`、`/mission/phase` |
| 输出 | `/avoid/offset`（`geometry_msgs/Vector3`，10 Hz） |
| 算法 | 点云压成 **360 个角度 bin**（每 bin 存最近距离）→ 二值化 → 左右膨胀 → 找 valley（连续空闲扇区）→ 每个 valley 取左/中/右候选 → 代价函数（偏离机头 + 偏离上次方向 + 距离项）→ 选中方向转为侧向偏移 |
| 参数 | `R_outside=1.6`、`max_offset=0.9`、`vfh_d_safe=0.8`、`vfh_delta=10` |
| 相对 APF 的优势 | 有"上次方向"记忆项，**减少左右振荡**；只看角度直方图，对单根柱子的绕行更稳定 |

---

### 3.5 点云（胡勋泽）——`src/pointcloud_hu`

**职责**：点云预处理 + 方环检测，输出几何目标给主控。

**处理流水线**（订阅 `/cloud_registered`）

原始点云 → VoxelGrid 降采样 → StatisticalOutlierRemoval 去噪 → ROI 裁剪（z 带通 + 距离门限）  → 方环 ROI 内取点求质心 → 发布环心
**关于环心**
+ 这里，我采用了包围盒，而没有聚类求中心来获取环的中心点。因为当环和墙离得很近的时候，我们的聚类会吧墙和环认为是一个目标。这个不能通过调小最小容差来解决，因为墙附近存在着我无法预计的噪声，这个数值很难调或者基本调不出来。
+ 包围盒大致是拿环出现区域对点云进行剪切。
    1. 这里宁可把环切掉一部分也不能太靠近我们的墙，因为墙的噪声会对我们的质心造成很大的影响，而环切掉一小部分，至少可以保证我们的中心仍然在环内！然后稍稍偏一点可以交给避障解决或者干脆直接飞过去了。
    2. 在z轴，发布点固定1.1m（takeoff 1.1 = world 1.2），然后注意虽然z我们不用质心，但是我们仍然要对环z方向进行剪裁。因为下面底座部分很难扫完，会增大误差，把他们裁掉就ok。

**输出**

| 话题 | 类型 | 说明 |
|---|---|---|
| `/pipeline_accumulated` `/pipeline_cropped` `/pipeline_filtered` `/pipeline_denoised` | `PointCloud2` | 五级调试可视化（RViz 可直接看中间结果） |
| `/pipeline_result` | `PointCloud2` | 按簇着色的结果 |
| **`/point_topic`** | **`pointcloud_hu/cloudpoint_msg_set`**（自定义） | 关键几何点数组 |

**自定义消息设计**
+ 我自定义了两个消息文件，一个是用来储存全部点的结构体，另一个是单个点。因为我想为之后发多个点留下优化空间（但实际上我们只发了穿环的环心）
+ 通过环心和点云分别通过两个话题发送~

**环心估计的取舍**：点云只能看到方环的**前半面**，直接求质心会使 z 偏低，因此 **z 固定取 1.2 m（已知几何）**，只计算 (x, y)。这是"用已知先验弥补观测不足"的工程折中。

---

## 四、系统架构

             ┌─────────────────────────────┐
             │   主控 mission（徐婧）        │──► /mavros/setpoint_raw/local
             │   唯一 setpoint 发布者 20Hz   │      （唯一控制出口）
             └───┬──────────┬──────────┬───┘
    /vision/*    │  /point_topic│  /avoid/offset
          ┌──────┴───┐  ┌───────┴──────┐  ┌┴─────────────┐
          │ 视觉节点  │  │ 点云节点      │  │ 避障节点      │
          │ (Python) │  │ (C++/PCL)    │  │ (C++/APF·VFH)│
          └──────────┘  └──────────────┘  └──────────────┘



### 话题接口

| 话题 | 类型 | 发布者 | 订阅者 | 频率 |
|---|---|---|---|---|
| `/mavros/setpoint_raw/local` | `PositionTarget` | 主控 | PX4 | 20 Hz |
| `/mavros/local_position/odom` | `Odometry` | MAVROS | 全体 | 50 Hz |
| `/usb_cam/image_raw` | `Image` | 相机 | 视觉 | 30 Hz |
| `/cloud_registered` | `PointCloud2` | 建图节点 | 点云/避障 | 10 Hz |
| `/mission/phase` | `String` | 主控 | 全体 | 变化时 + 1 Hz |
| `/vision/qr` `/vision/pad` | `String` | 视觉 | 主控 | 2 Hz |
| `/point_topic` | `cloudpoint_msg_set` | 点云 | 主控 | 10 Hz |
| `/avoid/offset` | `Vector3` | 避障 | 主控 | 10 Hz |

**三条铁律**

1. 只有主控发 setpoint；
2. 坐标统一用 `odom`（相对起飞点），`frame_id="map"`；
3. 所有消息填 `stamp`，主控按超时降级。

### 坐标系约定

//因为一开始大家没有约定好所以用了不一样的坐标系，所以有一个转换的步骤
//见上：显性takeoff，隐性odom实现
---

## 五、运行方式

### 编译

git clone https://github.com/SongHuiCheng0202/airhust-2026-final-group5.git
cd airhust-2026-final-group5

source /opt/ros/noetic/setup.zsh
catkin_make


### 方法1：.launch（点云 + 避障 + 视觉 + 主控 + 模型）
roslaunch mission_pkg team.launch

### 方法2：.sh
chmod +x master.sh
./master.sh

## 六、调试方法

### 降速，便于观察
rosrun mavros mavparam set MPC_XY_VEL_MAX 1.0

### 固定随机布局（复现同一套场地）
roslaunch airhust_complete_mission mission.launch seed:=42

### 查看避障输出
rostopic echo /avoid/offset

### 查看环心
rostopic echo /point_topic

## 七、提交物

airhust-2026-final-group5/
├── README.md                本说明
├── src/
│   ├── airhust_complete_mission/   官方环境包（world / models / launch）
│   ├── mission_pkg/                主控（C++，唯一 setpoint 发布者）
│   ├── vision_pkg/                 视觉前端（Python）
│   ├── avoid_pkg_vfh/              避障 VFH（C++）
│   └── pointcloud_hu/              点云与环检测（C++/PCL）
└── 第五关任务书.pdf

（为什么排版这么乱）（怒）

模型权重：Releases · v1.0-model （训练脚本 vision_pkg/scripts/make_pad_dataset.py，可自行复现）
