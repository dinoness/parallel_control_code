## 文件介绍
- `build_tif.m`：创建去除函数（TIF）
- `preprocess_surface_plane.m`：预处理面形数据（平面）
- `generate_dwell_points.m`：旧版规则网格/螺旋驻留点生成脚本
- `dwell_points_generation/plane_circle_raster.m`：脚本 1 — 平面圆形工件光栅轨迹构造与有序驻留点生成
- `solve_dwell_time.m`：脚本 2 — 求解驻留时间（兼容 `dwell_points_generation/` 并透传解析轨迹 `path_geom`）
- `velocity_planning/trapezoidal.m`：脚本 3 — 基于驻留时间的梯形速度规划（等时间间隔采样 + 可选前向去除仿真）
- `robot_cmd/generate_ctrl_cmd.m`：脚本 4 — 生成机器人 CTRL 混合轨迹 `.dat` 运行指令与 1 s 抽样预览 `.csv`

## 后续计划
1. 验证脚本的正确性
2. 优化模块和文件管理