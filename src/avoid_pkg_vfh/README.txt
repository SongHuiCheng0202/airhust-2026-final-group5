avoid_pkg (VFH)
===============

独立避障包，只输出 /avoid/offset（geometry_msgs/Vector3），
不发送 /mavros/setpoint_raw/local，不会和主控抢控制。

算法：VFH
---------
- 点云按机体角度压成 360 个 bin，每个 bin 存最近距离。
- 二值化：距离 < vfh_d_safe 视为阻塞。
- 膨胀：左右各扩 vfh_delta 个 bin。
- 找 valley：连续空闲扇区。
- 候选方向：每个 valley 的左、中、右。
- 代价：w_target * 偏离机头 + w_prev * 偏离上次方向 + w_clear / 距离。
- 选中方向与机头 0° 的差，转成侧向偏移，乘 max_offset 和距离系数。

接口
----
主控 -> 本节点： /mission/phase        std_msgs/String，值为 "AVOID" 时启用
本节点 -> 主控： /avoid/offset         geometry_msgs/Vector3，单位 m，本地 ENU
点云 -> 本节点： /pipeline_denoised    sensor_msgs/PointCloud2
本节点订阅     ： /mavros/local_position/odom nav_msgs/Odometry

启动
----
把 avoid_pkg 放进工作空间 src/：

  cd <workspace>
  catkin_make
  source devel/setup.bash

主控 launch 里加：

  <include file="$(find avoid_pkg)/launch/avoidance_node.launch"/>

或单独测试：

  roslaunch avoid_pkg avoidance_node.launch

主控侧叠加：

  desired_x += avoid_offset.x;
  desired_y += avoid_offset.y;

飞行打印
--------
每 0.5 s：

  [avoid] phase=AVOID d=1.23 ang=15 dir=25 flag=1 off=(0.10,-0.22) bins=42 pos=(...) yaw=0

  d   最近障碍距离
  ang 障碍在机体系的角度
  dir VFH 选中的机体系方向
  off 给主控的偏移
  bins 有效方向数

注意
----
【原始代码，已注释保留】（README 原始说明）
# 1. /pipeline_denoised 是 world 系时，world_offset_x/y 用 9.5/4.0；
#    如果是本地系，改成 0。

【修改后】
1. /pipeline_denoised 已由 pointcloud_hu 统一为 takeoff 坐标，
   world_offset_x/y 保持 0；节点会将原始 odom 减去 O0 后再与点云比较。
2. phase 不是 "AVOID" 时，输出 (0,0,0)。
3. 本节点不发 setpoint。
