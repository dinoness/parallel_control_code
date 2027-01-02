%% 基于驻留时间的梯形速度规划脚本（多段连续速度 + 解析几何精确映射）
% 流程（B 方案 - 脚本 3）：
%   1. 读取 solve_dwell_time.m 输出的含驻留时间 .mat 文件（需包含 path_geom 与 path_samples）
%   2. 将节点驻留时间 T_vec 无偏分配为各驻留段目标时长 dt_tgt
%   3. 执行运动学速度前瞻（最大速度 v_max、可选曲率向心加速度限速、前向加速/后向减速扫掠）
%   4. 对每一段以解析闭式解构造三段式梯形速度剖面（匀变速 ±a_max -> 匀速 v_c -> 匀变速 ±a_max），
%      保证段间速度连续、位移严格守恒、段时长在动力学可达范围内精确匹配目标驻留时长
%   5. 按等时间间隔 dt_s（默认 1 ms）全向量化采样，得到每个时间间隔结束时刻的绝对位置坐标
%      (x_mm, y_mm)、弧长位移 s_mm 以及结束时刻瞬时速度 (v_mm_s, vx_mm_s, vy_mm_s)
%   6. 可选执行前向去除仿真，定量对比“理论驻留时间残差”与“速度规划后实际轨迹残差”
%
% 输出变量（保存至 velocity_planning/ 目录，供脚本 4 生成控制器指令文件）：
%   dt_s        : 采样时间间隔（s，默认 0.001 s）
%   start_xy_mm : 1 × 2 double，轨迹初始点坐标 (t = 0)（mm）
%   x_mm, y_mm  : M × 1 double/single，每个等时间间隔结束时刻的绝对位置坐标（mm）
%   s_mm        : M × 1 double/single，每个等时间间隔结束时刻的累计弧长位移（mm）
%   v_mm_s      : M × 1 double/single，每个等时间间隔结束时刻的瞬时切向速率（mm/s）
%   vx_mm_s     : M × 1 double/single，每个等时间间隔结束时刻的 X 方向瞬时速度（mm/s）
%   vy_mm_s     : M × 1 double/single，每个等时间间隔结束时刻的 Y 方向瞬时速度（mm/s）
%   seg_profile : 各驻留段解析梯形速度参数结构体
%   plan_info   : 规划统计、动力学自检及前向仿真对比信息结构体

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
parent_dir = fileparts(script_dir);

% --- 1) 输入文件（solve_dwell_time.m 输出，留空 '' 时弹出选择框） ---
dwell_result_file = '';

% --- 2) 梯形速度规划动力学参数 ---
v_max_mm_s  = 15.0;   % 最大进给速度 (mm/s)
a_max_mm_s2 = 5.0;   % 最大加速度 (mm/s^2)
dt_s        = 0.001;  % 等时间采样间隔 (s)，默认 1 ms 对应控制器 1 kHz MOVE_PTABS

% 起止边界速度 (mm/s)
v_start_mm_s = 0.0;   % 轨迹起始瞬时速度 (mm/s)
v_end_mm_s   = 0.0;   % 轨迹结束瞬时速度 (mm/s)

% 是否启用圆弧曲率向心加速度限速（默认关闭）：
%   false : 仅约束沿轨迹切向加速度 |a_t| <= a_max_mm_s2（仍会在报告中统计向心与合成加速度）
%   true  : 在圆角/圆弧处额外限制 v <= sqrt(a_norm_max / |kappa|)，抑制法向加速度冲击
enable_curvature_limit = false;
a_norm_ratio           = 0.90; % 仅 enable_curvature_limit=true 生效：允许法向加速度占 a_max 的比例

% 首尾节点半格驻留时间 (0.5*T_1, 0.5*T_N) 处理方式：
%   'merge' : 并入第一段与最后一段运动时长（总运动时间严格等于 sum(T_vec)）
%   'hold'  : 单独记入 plan_info.start_hold_s / end_hold_s，留给脚本 4 生成 FORCE_HOLD
end_half_time_mode = 'merge';

% --- 3) 前向去除仿真校核开关 ---
enable_removal_verify = true;  % true = 用规划后等时间轨迹叠加 TIF 仿真，对比规划前后残差
sim_max_bin_mm        = 0.25;  % 仿真聚合最大弧长步长 (mm)，越小越精细，0.25 mm 兼顾高精度与速度
tif_interp_method     = 'linear';

% --- 4) 输出保存与绘图选项 ---
save_mat_file  = true;
save_as_single = false;        % true 可将大数组存为 single 减半体积；false 保持 double 全精度
output_dir     = script_dir;   % 默认输出到 velocity_planning/ 目录
output_prefix  = '';           % 留空 '' 自动按输入文件名与 v_max/a_max/dt 命名
show_plots     = true;

%% ========================== 2. 参数校验与加载输入数据 ==========================
t_all_start = tic;

assert(isscalar(v_max_mm_s) && v_max_mm_s > 0, 'v_max_mm_s 必须 > 0');
assert(isscalar(a_max_mm_s2) && a_max_mm_s2 > 0, 'a_max_mm_s2 必须 > 0');
assert(isscalar(dt_s) && dt_s > 0, 'dt_s 必须 > 0');
assert(v_start_mm_s >= 0 && v_start_mm_s <= v_max_mm_s, 'v_start_mm_s 必须在 [0, v_max_mm_s] 内');
assert(v_end_mm_s >= 0 && v_end_mm_s <= v_max_mm_s, 'v_end_mm_s 必须在 [0, v_max_mm_s] 内');
assert(any(strcmpi(end_half_time_mode, {'merge', 'hold'})), ...
    'end_half_time_mode 只能为 ''merge'' 或 ''hold''');

dwell_path = resolveInputPath(dwell_result_file, {parent_dir, script_dir}, ...
    '选择 solve_dwell_time.m 输出的驻留时间 .mat 文件');
S_dwell = load(dwell_path);

assert(isfield(S_dwell, 'T_vec') && isfield(S_dwell, 'x_stay_vec') && isfield(S_dwell, 'y_stay_vec'), ...
    '输入文件缺少 T_vec / x_stay_vec / y_stay_vec');

% 获取解析轨迹几何 path_geom 与沿路径采样信息 path_samples
[path_geom, path_samples] = loadPathGeometry(S_dwell, parent_dir);

T_vec      = double(S_dwell.T_vec(:));
x_stay_vec = double(S_dwell.x_stay_vec(:));
y_stay_vec = double(S_dwell.y_stay_vec(:));
s_stay_vec = double(path_samples.s_stay_vec(:));

N = numel(T_vec);
n_seg = N - 1;
assert(N >= 2, '驻留点数量必须 >= 2');
assert(numel(s_stay_vec) == N, 'path_samples.s_stay_vec 长度与 T_vec 不一致');
assert(all(T_vec >= 0), 'T_vec 中存在负值');

ds_seg = diff(s_stay_vec);
assert(all(ds_seg > 0), '驻留点累计弧长 s_stay_vec 必须严格递增');
total_length_mm = path_geom(end).s_end;

fprintf('================ 加载驻留时间与解析轨迹 ================\n');
fprintf('  输入文件   : %s\n', dwell_path);
fprintf('  驻留点数   : N=%d (驻留段 %d) | 解析图元=%d | 总弧长=%.2f mm\n', ...
    N, n_seg, numel(path_geom), total_length_mm);
fprintf('  驻留总时长 : %.2f s (%.2f min) | 单点时间 [%.4f, %.3f] s\n', ...
    sum(T_vec), sum(T_vec) / 60.0, min(T_vec), max(T_vec));
fprintf('  规划参数   : v_max=%.2f mm/s | a_max=%.2f mm/s^2 | dt=%.4f s (%.1f Hz) | 曲率限速=%d\n', ...
    v_max_mm_s, a_max_mm_s2, dt_s, 1.0 / dt_s, enable_curvature_limit);

%% ========================== 3. 节点时间分配与速度上限计算 ==========================
t_plan_start = tic;

% 3.1 节点驻留时间 -> 各驻留段目标运行时间
dt_tgt_seg = 0.5 * (T_vec(1:end-1) + T_vec(2:end));
if strcmpi(end_half_time_mode, 'merge')
    dt_tgt_seg(1)   = dt_tgt_seg(1)   + 0.5 * T_vec(1);
    dt_tgt_seg(end) = dt_tgt_seg(end) + 0.5 * T_vec(end);
    start_hold_s = 0.0;
    end_hold_s   = 0.0;
else
    start_hold_s = 0.5 * T_vec(1);
    end_hold_s   = 0.5 * T_vec(end);
end

v_tgt_seg = ds_seg ./ max(dt_tgt_seg, 1e-12);

% 3.2 计算各驻留段与各节点的最大允许速度（v_max + 可选曲率向心加速度限速）
v_lim_seg = repmat(v_max_mm_s, n_seg, 1);
if enable_curvature_limit
    a_norm_lim = a_norm_ratio * a_max_mm_s2;
    max_kappa_seg = computeMaxCurvaturePerSeg(path_geom, s_stay_vec);
    curved = max_kappa_seg > 1e-12;
    v_lim_seg(curved) = min(v_lim_seg(curved), sqrt(a_norm_lim ./ max_kappa_seg(curved)));
end

% 节点速度上限为相邻两段上限的较小值
v_lim_node = zeros(N, 1);
v_lim_node(1) = v_lim_seg(1);
v_lim_node(end) = v_lim_seg(end);
if N > 2
    v_lim_node(2:end-1) = min(v_lim_seg(1:end-1), v_lim_seg(2:end));
end

% 3.3 构造初始节点期望速度
v_node = zeros(N, 1);
v_node(1)   = min(v_start_mm_s, v_lim_node(1));
v_node(end) = min(v_end_mm_s,   v_lim_node(end));
if N > 2
    v_node(2:end-1) = min(0.5 * (v_tgt_seg(1:end-1) + v_tgt_seg(2:end)), v_lim_node(2:end-1));
end

% 3.4 前向-后向加速度可达性扫掠（Lookahead）
% 前向：限制相邻两节点间加速不超过 a_max
for k = 1:n_seg
    v_reach = sqrt(v_node(k)^2 + 2.0 * a_max_mm_s2 * ds_seg(k));
    if v_node(k + 1) > v_reach
        v_node(k + 1) = v_reach;
    end
end
% 后向：限制相邻两节点间减速不超过 a_max
for k = n_seg:-1:1
    v_reach = sqrt(v_node(k + 1)^2 + 2.0 * a_max_mm_s2 * ds_seg(k));
    if v_node(k) > v_reach
        v_node(k) = v_reach;
    end
end

%% ========================== 4. 逐段闭式梯形速度剖面求解 ==========================
seg_v_start = v_node(1:end-1);
seg_v_end   = v_node(2:end);
seg_v_cruise = zeros(n_seg, 1);
seg_t1      = zeros(n_seg, 1);
seg_t2      = zeros(n_seg, 1);
seg_t3      = zeros(n_seg, 1);
seg_a1      = zeros(n_seg, 1);
seg_a3      = zeros(n_seg, 1);
seg_dt_act  = zeros(n_seg, 1);
seg_status  = zeros(n_seg, 1);  % 0=精确匹配, 1=触发最短时间限幅(过快), -1=触发最长时间限幅(进速过高)

% 预分配最多 3 * n_seg 个恒加速度微段，用于后续向量化采样
ph_t0  = zeros(3 * n_seg, 1);
ph_t1  = zeros(3 * n_seg, 1);
ph_s0  = zeros(3 * n_seg, 1);
ph_v0  = zeros(3 * n_seg, 1);
ph_acc = zeros(3 * n_seg, 1);
ph_cnt = 0;

t_acc_cur = 0.0;
s_acc_cur = 0.0;

for k = 1:n_seg
    [vc, t1, t2, t3, a1, a3, dt_act, st] = solveSegmentTrapezoid( ...
        ds_seg(k), seg_v_start(k), seg_v_end(k), dt_tgt_seg(k), v_lim_seg(k), a_max_mm_s2);

    seg_v_cruise(k) = vc;
    seg_t1(k)       = t1;
    seg_t2(k)       = t2;
    seg_t3(k)       = t3;
    seg_a1(k)       = a1;
    seg_a3(k)       = a3;
    seg_dt_act(k)   = dt_act;
    seg_status(k)   = st;

    % 展开为 1~3 个恒加速度微段
    s_loc = s_acc_cur;
    t_loc = t_acc_cur;
    v_loc = seg_v_start(k);

    if t1 > 1e-13
        ph_cnt = ph_cnt + 1;
        ph_t0(ph_cnt)  = t_loc;
        ph_t1(ph_cnt)  = t_loc + t1;
        ph_s0(ph_cnt)  = s_loc;
        ph_v0(ph_cnt)  = v_loc;
        ph_acc(ph_cnt) = a1;
        s_loc = s_loc + v_loc * t1 + 0.5 * a1 * t1 * t1;
        t_loc = t_loc + t1;
        v_loc = vc;
    end

    if t2 > 1e-13
        ph_cnt = ph_cnt + 1;
        ph_t0(ph_cnt)  = t_loc;
        ph_t1(ph_cnt)  = t_loc + t2;
        ph_s0(ph_cnt)  = s_loc;
        ph_v0(ph_cnt)  = vc;
        ph_acc(ph_cnt) = 0.0;
        s_loc = s_loc + vc * t2;
        t_loc = t_loc + t2;
        v_loc = vc;
    end

    if t3 > 1e-13
        ph_cnt = ph_cnt + 1;
        ph_t0(ph_cnt)  = t_loc;
        ph_t1(ph_cnt)  = t_loc + t3;
        ph_s0(ph_cnt)  = s_loc;
        ph_v0(ph_cnt)  = v_loc;
        ph_acc(ph_cnt) = a3;
        t_loc = t_loc + t3;
    end

    t_acc_cur = t_loc;
    s_acc_cur = s_stay_vec(k + 1);
end

ph_t0  = ph_t0(1:ph_cnt);
ph_t1  = ph_t1(1:ph_cnt);
ph_s0  = ph_s0(1:ph_cnt);
ph_v0  = ph_v0(1:ph_cnt);
ph_acc = ph_acc(1:ph_cnt);

T_plan_exact_s = t_acc_cur;
t_solve_plan_s = toc(t_plan_start);

%% ========================== 5. 等时间间隔全向量化采样与解析映射 ==========================
t_sample_start = tic;

% 每个采样点 m = 1..M 对应第 m 个等时间间隔的结束时刻 t_m = m * dt_s
ratio_ticks = T_plan_exact_s / dt_s;
if abs(ratio_ticks - round(ratio_ticks)) < 1e-9
    M_samples = max(1, round(ratio_ticks));
else
    M_samples = max(1, ceil(ratio_ticks));
end
T_sampled_s = M_samples * dt_s;

t_query = (1:M_samples).' * dt_s;
t_eval  = min(t_query, T_plan_exact_s);

% 向量化定位每个时刻所属恒加速度微段
ph_edges = [ph_t0; T_plan_exact_s + max(eps(T_plan_exact_s) * 16, 1e-12)];
ph_idx   = discretize(t_eval, ph_edges);
ph_idx(isnan(ph_idx)) = ph_cnt;

dt_loc = t_eval - ph_t0(ph_idx);
s_mm   = ph_s0(ph_idx) + ph_v0(ph_idx) .* dt_loc + 0.5 .* ph_acc(ph_idx) .* (dt_loc .^ 2);
v_mm_s = ph_v0(ph_idx) + ph_acc(ph_idx) .* dt_loc;
a_tan_vec = ph_acc(ph_idx);

% 若最后一拍超过 T_plan_exact_s（补齐 < 1 个 dt_s 的零速尾拍），精确钳位到终点与终止速度
past_end = t_query >= T_plan_exact_s - 1e-12;
if any(past_end)
    s_mm(past_end)      = total_length_mm;
    v_mm_s(past_end)    = v_node(end);
    a_tan_vec(past_end) = 0.0;
end
s_mm   = min(max(s_mm, 0.0), total_length_mm);
v_mm_s = max(v_mm_s, 0.0);

% 向量化解析映射到绝对坐标 (x_mm, y_mm)、单位切向量与曲率
[x_mm, y_mm, tx_vec, ty_vec, kappa_vec] = evalPathGeomVectorized(path_geom, s_mm);

vx_mm_s = v_mm_s .* tx_vec;
vy_mm_s = v_mm_s .* ty_vec;

a_norm_vec  = (v_mm_s .^ 2) .* abs(kappa_vec);
a_total_vec = hypot(a_tan_vec, a_norm_vec);

start_xy_mm = [x_stay_vec(1), y_stay_vec(1)];
t_sample_s  = toc(t_sample_start);

%% ========================== 6. 运动学与几何硬自检 ==========================
% 6.1 边界检查
if isfield(S_dwell, 'dwell_info') && isfield(S_dwell.dwell_info, 'stay_info')
    si = S_dwell.dwell_info.stay_info;
    center_xy = si.center_xy_mm;
    R_stay    = si.stay_radius_mm;
else
    center_xy = [0.0, 0.0];
    R_stay    = max(hypot(x_stay_vec, y_stay_vec));
end

max_r_sampled = max(hypot(x_mm - center_xy(1), y_mm - center_xy(2)));
assert(max_r_sampled <= R_stay + 1e-6, ...
    '采样轨迹超出 stay_radius_mm！max_r = %.6f > R = %.6f', max_r_sampled, R_stay);

% 6.2 终点到达精度检查
end_pos_err_mm = hypot(x_mm(end) - x_stay_vec(end), y_mm(end) - y_stay_vec(end));
assert(end_pos_err_mm < 1e-6, '轨迹末点未到达终点：误差 = %.3e mm', end_pos_err_mm);

% 6.3 离散位置差分速度/加速度复核（包含 t=0 起点）
dx_step = diff([start_xy_mm(1); x_mm]);
dy_step = diff([start_xy_mm(2); y_mm]);
v_disc_max = max(hypot(dx_step, dy_step) / dt_s);
a_disc_tan_max = max(abs(diff([v_node(1); v_mm_s])) / dt_s);

max_v_plan     = max(v_mm_s);
max_atan_plan  = max(abs(a_tan_vec));
max_anorm_plan = max(a_norm_vec);
max_atot_plan  = max(a_total_vec);

assert(max_v_plan <= v_max_mm_s + 1e-6, ...
    '规划速度超出上限：%.6f > %.6f mm/s', max_v_plan, v_max_mm_s);
assert(max_atan_plan <= a_max_mm_s2 + 1e-6, ...
    '规划切向加速度超出上限：%.6f > %.6f mm/s^2', max_atan_plan, a_max_mm_s2);

% 各驻留段时长偏差统计
seg_dt_err  = seg_dt_act - dt_tgt_seg;
n_clamped_fast = sum(seg_status == 1);
n_clamped_slow = sum(seg_status == -1);
max_seg_dt_err = max(abs(seg_dt_err));
total_dt_err_s = sum(seg_dt_act) - sum(dt_tgt_seg);

%% ========================== 7. 可选：前向去除仿真校核 ==========================
verify_info = struct();
verify_info.enabled = enable_removal_verify;
Z_res_plan_grid = [];

if enable_removal_verify
    t_sim_start = tic;
    [verify_info, Z_res_plan_grid] = runForwardRemovalVerify( ...
        S_dwell, x_mm, y_mm, s_mm, dt_s, sim_max_bin_mm, tif_interp_method, parent_dir);
    verify_info.time_sim_s = toc(t_sim_start);
end

t_total_compute_s = toc(t_all_start);

%% ========================== 8. 打印汇总报告 ==========================
fprintf('\n================== 梯形速度规划汇总 ==================\n');
fprintf('  规划与采样耗时 : 规划 %.3f s | 采样 %.3f s | 总耗时 %.3f s\n', ...
    t_solve_plan_s, t_sample_s, t_total_compute_s);
fprintf('  总运动时间     : 目标 %.3f s (%.2f min) -> 规划 %.3f s (%.2f min) | 偏差 %+.4f s\n', ...
    sum(dt_tgt_seg), sum(dt_tgt_seg) / 60.0, T_plan_exact_s, T_plan_exact_s / 60.0, total_dt_err_s);
if strcmpi(end_half_time_mode, 'hold')
    fprintf('  起止额外停留   : 起点 %.4f s | 终点 %.4f s\n', start_hold_s, end_hold_s);
end
fprintf('  等间隔采样     : M=%d 点 | dt=%.4f s | 采样末时刻=%.3f s | 末点误差=%.2e mm\n', ...
    M_samples, dt_s, T_sampled_s, end_pos_err_mm);
fprintf('  速度统计       : peak=%.3f mm/s (上限 %.2f) | 离散差分峰值=%.3f mm/s | 结束速度=%.4f mm/s\n', ...
    max_v_plan, v_max_mm_s, v_disc_max, v_mm_s(end));
fprintf('  加速度统计     : |a_tan| max=%.3f (差分 %.3f, 上限 %.2f) | a_norm max=%.2f | |a_total| max=%.2f mm/s^2\n', ...
    max_atan_plan, a_disc_tan_max, a_max_mm_s2, max_anorm_plan, max_atot_plan);
fprintf('  段时长匹配     : 精确匹配=%d/%d | 过快限幅=%d | 进速限幅=%d | 最大单段偏差=%.4f s\n', ...
    sum(seg_status == 0), n_seg, n_clamped_fast, n_clamped_slow, max_seg_dt_err);
fprintf('  轨迹边界自检   : max_r=%.6f mm <= %.3f mm [PASS]\n', max_r_sampled, R_stay);
if verify_info.enabled && verify_info.success
    fprintf('  ------------------------------------------------------\n');
    fprintf('  [前向去除仿真校核] 聚合点数=%d (<= %.2f mm/段) | 仿真耗时=%.2f s\n', ...
        verify_info.n_bins, sim_max_bin_mm, verify_info.time_sim_s);
    fprintf('    全控制区 RMS(去平面) : 理论 %.2f nm -> 规划后 %.2f nm (变化 %+.2f nm)\n', ...
        verify_info.theory_dt_rms_all_nm, verify_info.plan_dt_rms_all_nm, ...
        verify_info.plan_dt_rms_all_nm - verify_info.theory_dt_rms_all_nm);
    if ~isnan(verify_info.plan_dt_rms_eval_nm)
        fprintf('    核心口径 RMS(去平面) : 理论 %.2f nm -> 规划后 %.2f nm (变化 %+.2f nm, 收敛率 %.2f%%)\n', ...
            verify_info.theory_dt_rms_eval_nm, verify_info.plan_dt_rms_eval_nm, ...
            verify_info.plan_dt_rms_eval_nm - verify_info.theory_dt_rms_eval_nm, ...
            verify_info.plan_conv_eval_pct);
    end
elseif verify_info.enabled && ~verify_info.success
    fprintf('  [前向去除仿真跳过] %s\n', verify_info.message);
end
fprintf('======================================================\n');

%% ========================== 9. 打包并保存 .mat ==========================
seg_profile = struct();
seg_profile.s_start_mm   = s_stay_vec(1:end-1);
seg_profile.s_end_mm     = s_stay_vec(2:end);
seg_profile.ds_mm        = ds_seg;
seg_profile.dt_tgt_s     = dt_tgt_seg;
seg_profile.dt_act_s     = seg_dt_act;
seg_profile.dt_err_s     = seg_dt_err;
seg_profile.v_start_mm_s = seg_v_start;
seg_profile.v_cruise_mm_s = seg_v_cruise;
seg_profile.v_end_mm_s   = seg_v_end;
seg_profile.t1_s         = seg_t1;
seg_profile.t2_s         = seg_t2;
seg_profile.t3_s         = seg_t3;
seg_profile.a1_mm_s2     = seg_a1;
seg_profile.a3_mm_s2     = seg_a3;
seg_profile.status       = seg_status;

plan_info = struct();
plan_info.method                 = 'trapezoidal';
plan_info.dwell_result_file      = dwell_path;
plan_info.v_max_mm_s             = v_max_mm_s;
plan_info.a_max_mm_s2            = a_max_mm_s2;
plan_info.dt_s                   = dt_s;
plan_info.enable_curvature_limit = enable_curvature_limit;
plan_info.a_norm_ratio           = a_norm_ratio;
plan_info.end_half_time_mode     = lower(end_half_time_mode);
plan_info.start_hold_s           = start_hold_s;
plan_info.end_hold_s             = end_hold_s;
plan_info.v_start_mm_s           = v_node(1);
plan_info.v_end_mm_s             = v_mm_s(end);
plan_info.vx_end_mm_s            = vx_mm_s(end);
plan_info.vy_end_mm_s            = vy_mm_s(end);
plan_info.start_xy_mm            = start_xy_mm;
plan_info.end_xy_mm              = [x_mm(end), y_mm(end)];
plan_info.center_xy_mm           = center_xy;
plan_info.stay_radius_mm         = R_stay;
plan_info.max_sampled_radius_mm  = max_r_sampled;
plan_info.total_length_mm        = total_length_mm;
plan_info.num_samples            = M_samples;
plan_info.num_dwell_points       = N;
plan_info.T_target_motion_s      = sum(dt_tgt_seg);
plan_info.T_plan_exact_s         = T_plan_exact_s;
plan_info.T_sampled_s            = T_sampled_s;
plan_info.total_dt_err_s         = total_dt_err_s;
plan_info.max_seg_dt_err_s       = max_seg_dt_err;
plan_info.n_clamped_fast         = n_clamped_fast;
plan_info.n_clamped_slow         = n_clamped_slow;
plan_info.max_v_mm_s             = max_v_plan;
plan_info.max_v_disc_mm_s        = v_disc_max;
plan_info.max_a_tan_mm_s2        = max_atan_plan;
plan_info.max_a_tan_disc_mm_s2   = a_disc_tan_max;
plan_info.max_a_norm_mm_s2       = max_anorm_plan;
plan_info.max_a_total_mm_s2      = max_atot_plan;
plan_info.verify_info            = verify_info;
plan_info.created_at             = datestr(now, 'yyyy-mm-dd HH:MM:SS');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        [~, src_name, ~] = fileparts(dwell_path);
        src_tag = regexprep(src_name, '^dwell_result_', '');
        output_prefix = sprintf('vel_plan_trap_%s_v%s_a%s_dt%sms', ...
            src_tag, fmtNumToken(v_max_mm_s), fmtNumToken(a_max_mm_s2), fmtNumToken(dt_s * 1e3));
    end
    out_filepath = fullfile(output_dir, [output_prefix, '.mat']);

    if save_as_single
        x_save  = single(x_mm);
        y_save  = single(y_mm);
        s_save  = single(s_mm);
        v_save  = single(v_mm_s);
        vx_save = single(vx_mm_s);
        vy_save = single(vy_mm_s);
    else
        x_save  = x_mm;
        y_save  = y_mm;
        s_save  = s_mm;
        v_save  = v_mm_s;
        vx_save = vx_mm_s;
        vy_save = vy_mm_s;
    end

    % 统一字段名写入 .mat
    S_out = struct();
    S_out.dt_s        = dt_s;
    S_out.start_xy_mm = start_xy_mm;
    S_out.x_mm        = x_save;
    S_out.y_mm        = y_save;
    S_out.s_mm        = s_save;
    S_out.v_mm_s      = v_save;
    S_out.vx_mm_s     = vx_save;
    S_out.vy_mm_s     = vy_save;
    S_out.seg_profile = seg_profile;
    S_out.plan_info   = plan_info;

    % 若数据未压缩体积超过 1.5 GB 自动切换 -v7.3，否则使用标准压缩格式
    est_bytes = double(M_samples) * 6 * (8 - 4 * double(save_as_single));
    if est_bytes > 1.5e9
        save(out_filepath, '-struct', 'S_out', '-v7.3');
    else
        save(out_filepath, '-struct', 'S_out');
    end
    fprintf('已保存速度规划结果文件: %s\n', out_filepath);
end

%% ========================== 10. 2×3 综合诊断可视化 ==========================
if show_plots
    fig = figure('Name', '梯形速度规划诊断', 'Color', 'w', 'Position', [50, 50, 1440, 800]);
    tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('梯形速度规划 [总时长 %.2f min | v_{max}=%.1f mm/s | a_{max}=%.1f mm/s^2 | dt=%.1f ms | M=%d]', ...
        T_sampled_s / 60.0, v_max_mm_s, a_max_mm_s2, dt_s * 1e3, M_samples), 'FontWeight', 'bold');

    % 绘图降采样步长（保持图形流畅，同时不丢失趋势）
    p_stride = max(1, floor(M_samples / 20000));
    p_idx = 1:p_stride:M_samples;
    if p_idx(end) ~= M_samples
        p_idx(end + 1) = M_samples;
    end
    t_plot = t_query(p_idx);

    % (1,1) 全程速度曲线 v(t)
    nexttile(tl);
    plot(t_plot, v_mm_s(p_idx), 'b-', 'LineWidth', 1.0, 'DisplayName', '瞬时速率 v(t)');
    hold on;
    yline(v_max_mm_s, 'r--', 'LineWidth', 1.1, 'DisplayName', sprintf('v_{max}=%.1f', v_max_mm_s));
    hold off;
    grid on; box on;
    xlabel('时间 t (s)'); ylabel('速度 (mm/s)');
    title(sprintf('全程速度曲线 (peak=%.2f mm/s)', max_v_plan));
    legend('Location', 'best');

    % (1,2) 加速度曲线（切向 + 向心/合成）
    nexttile(tl);
    plot(t_plot, a_tan_vec(p_idx), 'b-', 'LineWidth', 0.9, 'DisplayName', '切向 a_t');
    hold on;
    plot(t_plot, a_norm_vec(p_idx), 'Color', [0.92 0.48 0.10], 'LineWidth', 0.9, 'DisplayName', '向心 a_n');
    yline(a_max_mm_s2, 'r--', 'LineWidth', 1.0, 'DisplayName', sprintf('±a_{max}=%.1f', a_max_mm_s2));
    yline(-a_max_mm_s2, 'r--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    hold off;
    grid on; box on;
    xlabel('时间 t (s)'); ylabel('加速度 (mm/s^2)');
    title(sprintf('加速度曲线 (|a_t|_{max}=%.2f, a_{n,max}=%.1f)', max_atan_plan, max_anorm_plan));
    legend('Location', 'best');

    % (1,3) 局部窗口梯形速度细节（前 15 s 或全长）
    nexttile(tl);
    t_win_end = min(15.0, T_sampled_s);
    n_win = min(M_samples, max(2, round(t_win_end / dt_s)));
    win_stride = max(1, floor(n_win / 5000));
    w_idx = 1:win_stride:n_win;
    plot(t_query(w_idx), v_mm_s(w_idx), 'b-', 'LineWidth', 1.3, 'DisplayName', '切向速率 v');
    hold on;
    plot(t_query(w_idx), vx_mm_s(w_idx), '--', 'Color', [0.15 0.65 0.25], 'LineWidth', 0.9, 'DisplayName', 'v_x');
    plot(t_query(w_idx), vy_mm_s(w_idx), ':',  'Color', [0.85 0.20 0.20], 'LineWidth', 1.1, 'DisplayName', 'v_y');
    hold off;
    grid on; box on;
    xlabel('时间 t (s)'); ylabel('速度 (mm/s)');
    title(sprintf('起步阶段速度细节 (0 ~ %.1f s)', t_win_end));
    legend('Location', 'best');

    % (2,1) 轨迹空间速度分布
    nexttile(tl);
    scatter(x_mm(p_idx), y_mm(p_idx), 6, v_mm_s(p_idx), 'filled');
    axis equal tight; grid on; box on;
    colormap(gca, jet); cb = colorbar; ylabel(cb, '速度 (mm/s)');
    xlabel('X (mm)'); ylabel('Y (mm)');
    title('轨迹空间速度分布');

    % (2,2) 各驻留段时长偏差 dt_act - dt_tgt
    nexttile(tl);
    plot(1:n_seg, seg_dt_err * 1e3, 'b-', 'LineWidth', 1.0);
    grid on; box on;
    xlabel('驻留段序号 k'); ylabel('时长偏差 (ms)');
    title(sprintf('单段时长偏差 (限幅段=%d, 最大=%.2f ms)', ...
        n_clamped_fast + n_clamped_slow, max_seg_dt_err * 1e3));

    % (2,3) 前向去除残差云图（或速度直方图）
    nexttile(tl);
    if verify_info.enabled && verify_info.success && ~isempty(Z_res_plan_grid)
        res_lim = max(5.0, prctileCompat(abs(verify_info.H_res_plan), 98));
        hImg = imagesc(S_dwell.x_surf, S_dwell.y_surf, Z_res_plan_grid);
        set(hImg, 'AlphaData', ~isnan(Z_res_plan_grid));
        set(gca, 'YDir', 'normal', 'Color', [0.94 0.94 0.94]);
        axis equal tight; colormap(gca, jet); clim([-res_lim, res_lim]);
        cb = colorbar; ylabel(cb, '残余误差 (nm)');
        xlabel('X (mm)'); ylabel('Y (mm)');
        title(sprintf('规划后前向仿真残差\n核心RMS: 理论 %.2f -> 实际 %.2f nm', ...
            verify_info.theory_dt_rms_eval_nm, verify_info.plan_dt_rms_eval_nm));
    else
        histogram(v_mm_s(p_idx), 40, 'FaceColor', [0.20 0.55 0.85]);
        grid on; box on;
        xlabel('速度 (mm/s)'); ylabel('采样点频数');
        title('速度分布直方图');
    end
end

%% ========================== 本地核心函数 ==========================

function [vc, t1, t2, t3, a1, a3, dt_act, status] = solveSegmentTrapezoid(L, vs, ve, dt_tgt, v_lim, a_max)
    % 求解单段精确时长三段式梯形速度剖面：
    %   Phase 1: vs -> vc (加速度 a1 ∈ {+a_max, 0, -a_max}, 时长 t1)
    %   Phase 2: vc 匀速巡航 (时长 t2 >= 0)
    %   Phase 3: vc -> ve (加速度 a3 ∈ {+a_max, 0, -a_max}, 时长 t3)
    % 返回：巡航速度 vc、三阶段时长、加减速度符号、实际时长 dt_act 及状态码 status

    tol = 1e-12;
    v_lo = min(vs, ve);
    v_hi = max(vs, ve);
    t_ramp = (v_hi - v_lo) / a_max;
    d_direct = (v_hi^2 - v_lo^2) / (2.0 * a_max);

    % 1) 计算最短可行时间 dt_min（先加后减或限幅梯形）
    v_tri = sqrt(max(0.5 * (vs^2 + ve^2) + a_max * L, v_hi^2));
    if v_tri <= v_lim + tol
        dt_min = (2.0 * v_tri - vs - ve) / a_max;
        vc_fast = min(v_tri, v_lim);
        t2_fast = 0.0;
    else
        d_acc = (v_lim^2 - vs^2) / (2.0 * a_max);
        d_dec = (v_lim^2 - ve^2) / (2.0 * a_max);
        d_cr  = max(L - d_acc - d_dec, 0.0);
        dt_min  = (v_lim - vs) / a_max + d_cr / v_lim + (v_lim - ve) / a_max;
        vc_fast = v_lim;
        t2_fast = d_cr / v_lim;
    end

    % 2) 计算最长可行时间 dt_max（下探谷速）
    d_stop = (vs^2 + ve^2) / (2.0 * a_max);
    if d_stop <= L + tol
        dt_max = Inf;
        v_val  = 0.0;
    else
        v_val  = sqrt(max(0.5 * (vs^2 + ve^2) - a_max * L, 0.0));
        dt_max = (vs + ve - 2.0 * v_val) / a_max;
    end

    % 3) 判断目标时间是否落在可行区间内
    if dt_tgt <= dt_min + tol
        status = double(dt_tgt < dt_min - 1e-9);
        vc = vc_fast;
        t1 = (vc - vs) / a_max;
        t3 = (vc - ve) / a_max;
        t2 = max(t2_fast, 0.0);
        a1 = +a_max * double(t1 > tol);
        a3 = -a_max * double(t3 > tol);
        dt_act = t1 + t2 + t3;
        return;
    end

    if dt_tgt >= dt_max - tol
        status = -1;
        vc = v_val;
        t1 = (vs - vc) / a_max;
        t3 = (ve - vc) / a_max;
        t2 = 0.0;
        a1 = -a_max * double(t1 > tol);
        a3 = +a_max * double(t3 > tol);
        dt_act = t1 + t3;
        return;
    end

    % 4) 目标时间严格可行，分三区闭式求唯一巡航速度 vc
    status = 0;
    T = dt_tgt;
    D_lo = d_direct + v_lo * max(T - t_ramp, 0.0);
    D_hi = d_direct + v_hi * max(T - t_ramp, 0.0);

    if L >= D_lo - tol && L <= D_hi + tol
        % 中间区：同向加/减速 + 中间匀速，D(vc) 线性
        if T > t_ramp + tol
            vc = (L - d_direct) / (T - t_ramp);
            vc = min(max(vc, v_lo), v_hi);
        else
            vc = ve;
        end
    elseif L > D_hi + tol
        % 上凸区（先加速到 vc > v_hi，匀速，再减速到 ve）：二次方程取较小根
        B = a_max * T + vs + ve;
        C = a_max * L + 0.5 * (vs^2 + ve^2);
        disc = max(B * B - 4.0 * C, 0.0);
        vc = 0.5 * (B - sqrt(disc));
        vc = min(max(vc, v_hi), v_lim);
    else
        % 下凹区（先减速到 vc < v_lo，匀速，再加速到 ve）：二次方程取较大根
        B2 = a_max * T - vs - ve;
        C2 = 0.5 * (vs^2 + ve^2) - a_max * L;
        disc = max(B2 * B2 - 4.0 * C2, 0.0);
        vc = 0.5 * (-B2 + sqrt(disc));
        vc = min(max(vc, 0.0), v_lo);
    end

    t1 = abs(vc - vs) / a_max;
    t3 = abs(ve - vc) / a_max;
    t2 = max(T - t1 - t3, 0.0);

    if t1 > tol
        a1 = sign(vc - vs) * a_max;
    else
        t1 = 0.0;
        a1 = 0.0;
    end
    if t3 > tol
        a3 = sign(ve - vc) * a_max;
    else
        t3 = 0.0;
        a3 = 0.0;
    end

    dt_act = t1 + t2 + t3;
end

function max_kap_seg = computeMaxCurvaturePerSeg(path_geom, s_stay_vec)
    % 计算每个驻留段 [s_stay_vec(k), s_stay_vec(k+1)] 所跨越解析图元中的最大曲率 |kappa|
    n_seg = numel(s_stay_vec) - 1;
    max_kap_seg = zeros(n_seg, 1);

    n_geom = numel(path_geom);
    g_s0 = [path_geom.s_start].';
    g_s1 = [path_geom.s_end].';
    g_kap = zeros(n_geom, 1);
    for i = 1:n_geom
        if strcmp(path_geom(i).type, 'arc') && isfinite(path_geom(i).radius) && path_geom(i).radius > 0
            g_kap(i) = 1.0 / path_geom(i).radius;
        end
    end

    j = 1;
    for k = 1:n_seg
        sa = s_stay_vec(k);
        sb = s_stay_vec(k + 1);
        while j < n_geom && g_s1(j) <= sa + 1e-12
            j = j + 1;
        end
        m = j;
        k_max = 0.0;
        while m <= n_geom && g_s0(m) < sb - 1e-12
            if g_kap(m) > k_max
                k_max = g_kap(m);
            end
            m = m + 1;
        end
        max_kap_seg(k) = k_max;
    end
end

function [x_vec, y_vec, tx_vec, ty_vec, kap_vec] = evalPathGeomVectorized(path_geom, s_query)
    % 全向量化解析求值：将弧长向量 s_query 映射到精确二维坐标、单位切向量与有符号曲率
    M = numel(s_query);
    K = numel(path_geom);

    s_start = [path_geom.s_start].';
    s_len   = [path_geom.length].';
    s_total = path_geom(end).s_end;

    is_line_seg = strcmp({path_geom.type}.', 'line');

    p_start_all = vertcat(path_geom.p_start);
    p_end_all   = vertcat(path_geom.p_end);
    dp_all      = p_end_all - p_start_all;
    tx_line_all = dp_all(:, 1) ./ max(s_len, eps);
    ty_line_all = dp_all(:, 2) ./ max(s_len, eps);

    center_all  = vertcat(path_geom.center);
    radius_all  = [path_geom.radius].';
    th0_all     = [path_geom.theta_start].';
    th1_all     = [path_geom.theta_end].';
    dth_all     = th1_all - th0_all;
    sgn_all     = sign(dth_all);
    sgn_all(sgn_all == 0) = 1;

    edges = [s_start; s_total + max(eps(s_total) * 16, 1e-12)];
    seg_idx = discretize(s_query, edges);
    seg_idx(isnan(seg_idx)) = K;

    u_frac = (s_query - s_start(seg_idx)) ./ max(s_len(seg_idx), eps);
    u_frac = min(max(u_frac, 0.0), 1.0);

    x_vec   = zeros(M, 1);
    y_vec   = zeros(M, 1);
    tx_vec  = zeros(M, 1);
    ty_vec  = zeros(M, 1);
    kap_vec = zeros(M, 1);

    mask_line = is_line_seg(seg_idx);
    if any(mask_line)
        si = seg_idx(mask_line);
        uf = u_frac(mask_line);
        x_vec(mask_line)  = p_start_all(si, 1) + uf .* dp_all(si, 1);
        y_vec(mask_line)  = p_start_all(si, 2) + uf .* dp_all(si, 2);
        tx_vec(mask_line) = tx_line_all(si);
        ty_vec(mask_line) = ty_line_all(si);
        kap_vec(mask_line) = 0.0;
    end

    mask_arc = ~mask_line;
    if any(mask_arc)
        si = seg_idx(mask_arc);
        uf = u_frac(mask_arc);
        th = th0_all(si) + uf .* dth_all(si);
        c_th = cos(th);
        s_th = sin(th);
        r_a  = radius_all(si);
        sg   = sgn_all(si);

        x_vec(mask_arc)   = center_all(si, 1) + r_a .* c_th;
        y_vec(mask_arc)   = center_all(si, 2) + r_a .* s_th;
        tx_vec(mask_arc)  = sg .* (-s_th);
        ty_vec(mask_arc)  = sg .* c_th;
        kap_vec(mask_arc) = sg ./ r_a;
    end
end

function [path_geom, path_samples] = loadPathGeometry(S_dwell, parent_dir)
    if isfield(S_dwell, 'path_geom') && isfield(S_dwell, 'path_samples')
        path_geom    = S_dwell.path_geom;
        path_samples = S_dwell.path_samples;
        return;
    end

    % 向后兼容：尝试从 dwell_info.dwell_points_file 自动回查解析轨迹
    if isfield(S_dwell, 'dwell_info') && isfield(S_dwell.dwell_info, 'dwell_points_file')
        cand_file = S_dwell.dwell_info.dwell_points_file;
        if ~isfile(cand_file)
            [~, fn, ext] = fileparts(cand_file);
            cand_alt = fullfile(parent_dir, 'dwell_points_generation', [fn, ext]);
            if isfile(cand_alt)
                cand_file = cand_alt;
            end
        end
        if isfile(cand_file)
            S_pts = load(cand_file);
            if isfield(S_pts, 'path_geom') && isfield(S_pts, 'path_samples')
                path_geom    = S_pts.path_geom;
                path_samples = S_pts.path_samples;
                return;
            end
        end
    end

    error(['输入的驻留时间文件缺少 path_geom / path_samples！\n' ...
           '请先使用 dwell_points_generation/plane_circle_raster.m 生成有序轨迹驻留点，' ...
           '再运行 solve_dwell_time.m 求解后传入本脚本。']);
end

function [vinfo, Z_res_plan_grid] = runForwardRemovalVerify(S_dwell, x_mm, y_mm, s_mm, dt_s, max_bin_mm, interp_method, parent_dir)
    % 按最大弧长步长 max_bin_mm 将 1 ms 轨迹聚合为加权仿真点，叠加原始 TIF 快速计算实际去除量
    vinfo = struct();
    vinfo.enabled = true;
    vinfo.success = false;
    vinfo.message = '';
    Z_res_plan_grid = [];

    if ~isfield(S_dwell, 'x_ctrl') || ~isfield(S_dwell, 'y_ctrl') || ~isfield(S_dwell, 'H_target') ...
            || ~isfield(S_dwell, 'dwell_info') || ~isfield(S_dwell.dwell_info, 'tif_file')
        vinfo.message = 'dwell_result 文件缺少控制点或 tif_file 字段';
        return;
    end

    tif_path = S_dwell.dwell_info.tif_file;
    if ~isfile(tif_path)
        [~, fn, ext] = fileparts(tif_path);
        cand = fullfile(parent_dir, [fn, ext]);
        if isfile(cand)
            tif_path = cand;
        else
            vinfo.message = sprintf('找不到 TIF 文件: %s', tif_path);
            return;
        end
    end

    S_tif = load(tif_path);
    R_tif = double(S_tif.R_tif);
    x_tif = double(S_tif.x_tif(:).');
    y_tif = double(S_tif.y_tif(:).');

    % 按累计弧长分箱（每个 bin 跨度 <= max_bin_mm），总权重严格等于 M * dt_s
    bin_id = floor(s_mm / max(max_bin_mm, 1e-3)) + 1;
    [~, ~, g_idx] = unique(bin_id, 'stable');
    n_bins = max(g_idx);

    counts = accumarray(g_idx, 1.0, [n_bins, 1]);
    x_bin  = accumarray(g_idx, x_mm, [n_bins, 1]) ./ counts;
    y_bin  = accumarray(g_idx, y_mm, [n_bins, 1]) ./ counts;
    w_t    = counts * dt_s;

    x_ctrl   = double(S_dwell.x_ctrl(:));
    y_ctrl   = double(S_dwell.y_ctrl(:));
    H_target = double(S_dwell.H_target(:));
    M_ctrl   = numel(x_ctrl);

    [Xt, Yt] = meshgrid(x_tif, y_tif);
    nz_t = R_tif > 0;
    rx_max = max(abs(Xt(nz_t))) + abs(x_tif(2) - x_tif(1));
    ry_max = max(abs(Yt(nz_t))) + abs(y_tif(2) - y_tif(1));

    use_method = lower(interp_method);
    if strcmp(use_method, 'makima') && verLessThan('matlab', '9.7')
        use_method = 'cubic';
    end
    F_interp = griddedInterpolant({y_tif, x_tif}, R_tif, use_method, 'none');

    [xc_sorted, sort_idx] = sort(x_ctrl);
    yc_sorted = y_ctrl(sort_idx);

    H_pred_plan = zeros(M_ctrl, 1);
    for j = 1:n_bins
        xs = x_bin(j);
        ys = y_bin(j);
        i1 = lowerBound(xc_sorted, xs - rx_max);
        i2 = upperBound(xc_sorted, xs + rx_max);
        if i1 > i2
            continue;
        end
        yc_sub = yc_sorted(i1:i2);
        in_y = (yc_sub >= ys - ry_max) & (yc_sub <= ys + ry_max);
        if ~any(in_y)
            continue;
        end
        loc_idx = (i1 - 1) + find(in_y);
        vals = F_interp(yc_sorted(loc_idx) - ys, xc_sorted(loc_idx) - xs);
        keep = ~isnan(vals) & (vals > 0);
        if any(keep)
            rows = sort_idx(loc_idx(keep));
            H_pred_plan(rows) = H_pred_plan(rows) + vals(keep) * w_t(j);
        end
    end

    H_res_plan    = H_target - H_pred_plan;
    H_res_plan_dt = removePlaneVec(x_ctrl, y_ctrl, H_res_plan);

    vinfo.success = true;
    vinfo.n_bins  = n_bins;
    vinfo.H_res_plan = H_res_plan;
    vinfo.theory_dt_rms_all_nm = S_dwell.dwell_info.res_dt_rms_all_nm;
    vinfo.plan_rms_all_nm      = sqrt(mean(H_res_plan .^ 2));
    vinfo.plan_dt_rms_all_nm   = sqrt(mean(H_res_plan_dt .^ 2));
    vinfo.plan_dt_pv_all_nm    = max(H_res_plan_dt) - min(H_res_plan_dt);

    eval_r = S_dwell.dwell_info.eval_radius_mm;
    eval_mask = hypot(x_ctrl, y_ctrl) <= (eval_r + 1e-12);
    if any(eval_mask)
        hr_ev_dt = removePlaneVec(x_ctrl(eval_mask), y_ctrl(eval_mask), H_res_plan(eval_mask));
        vinfo.theory_dt_rms_eval_nm = S_dwell.dwell_info.res_dt_rms_eval_nm;
        vinfo.plan_dt_rms_eval_nm   = sqrt(mean(hr_ev_dt .^ 2));
        vinfo.plan_dt_pv_eval_nm    = max(hr_ev_dt) - min(hr_ev_dt);
        vinfo.plan_conv_eval_pct    = (1.0 - vinfo.plan_dt_rms_eval_nm / max(S_dwell.dwell_info.init_rms_eval_nm, eps)) * 100.0;
    else
        vinfo.theory_dt_rms_eval_nm = NaN;
        vinfo.plan_dt_rms_eval_nm   = NaN;
        vinfo.plan_dt_pv_eval_nm    = NaN;
        vinfo.plan_conv_eval_pct    = NaN;
    end

    if isfield(S_dwell, 'Z_res_grid')
        Z_res_plan_grid = nan(size(S_dwell.Z_res_grid));
        ctrl_mask = ~isnan(S_dwell.Z_res_grid);
        if nnz(ctrl_mask) == M_ctrl
            Z_res_plan_grid(ctrl_mask) = H_res_plan;
        end
    end
end

function fullpath = resolveInputPath(fname, search_dirs, dlg_title)
    if isempty(fname)
        dlg_dir = search_dirs{1};
        if ~isfolder(dlg_dir)
            dlg_dir = search_dirs{end};
        end
        [fn, fp] = uigetfile(fullfile(dlg_dir, '*.mat'), dlg_title);
        assert(~isequal(fn, 0), '用户取消选择文件: %s', dlg_title);
        fullpath = fullfile(fp, fn);
    elseif isfile(fname)
        fullpath = fname;
    else
        for k = 1:numel(search_dirs)
            cand = fullfile(search_dirs{k}, fname);
            if isfile(cand)
                fullpath = cand;
                return;
            end
        end
        error('找不到输入文件: %s', fname);
    end
end

function idx = lowerBound(sorted_vec, target)
    lo = 1;
    hi = numel(sorted_vec) + 1;
    while lo < hi
        mid = floor((lo + hi) / 2);
        if sorted_vec(mid) < target
            lo = mid + 1;
        else
            hi = mid;
        end
    end
    idx = lo;
end

function idx = upperBound(sorted_vec, target)
    lo = 1;
    hi = numel(sorted_vec) + 1;
    while lo < hi
        mid = floor((lo + hi) / 2);
        if sorted_vec(mid) <= target
            lo = mid + 1;
        else
            hi = mid;
        end
    end
    idx = lo - 1;
end

function z_dt = removePlaneVec(x, y, z)
    A = [x(:), y(:), ones(numel(z), 1)];
    c = A \ z(:);
    z_dt = z(:) - A * c;
end

function val = prctileCompat(vec, p)
    v = sort(vec(~isnan(vec)));
    if isempty(v)
        val = NaN;
        return;
    end
    idx = 1 + (numel(v) - 1) * (p / 100.0);
    lo = floor(idx);
    hi = ceil(idx);
    if lo == hi
        val = v(lo);
    else
        val = v(lo) * (hi - idx) + v(hi) * (idx - lo);
    end
end

function tok = fmtNumToken(val)
    tok = strrep(sprintf('%.4g', val), '.', 'p');
    tok = strrep(tok, '-', 'm');
end
