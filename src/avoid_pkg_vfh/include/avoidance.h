#ifndef AVOIDANCE_H
#define AVOIDANCE_H

#include <cmath>

#define BIN_NUM 360
#define NO_OBSTACLE 100.0f

// 点云直方图：每个方向最近距离
extern float bin_range[BIN_NUM];

// 最近障碍
extern float distance_c;
extern float angle_c;
extern bool  flag_collision_avoidance;

// 机体偏航
extern float yaw;

// 参数
extern float R_outside;     // 激活距离
extern float max_offset;    // 偏移限幅

extern float vfh_d_safe;    // 小于这个距离算阻塞
extern int   vfh_delta;     // 膨胀角
extern float vfh_w_target;  // 朝机头权重
extern float vfh_w_prev;    // 平滑权重
extern float vfh_w_clear;   // 离障碍距离权重

extern int   vfh_last_dir;
extern bool  vfh_inited;

void vfh_clear_bins();
bool vfh_choose_dir(int &best_dir);
void vfh_offset(float &offset_x, float &offset_y);

#endif
