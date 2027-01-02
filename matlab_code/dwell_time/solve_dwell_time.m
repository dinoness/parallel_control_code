%% 驻留时间求解脚本（稀疏矩阵构建 + 带平滑正则的 FISTA 非负最小二乘）
% 数学逻辑：
%   1. 基于预处理后的初始面形 (surface_*.mat)，提取有效控制点并加上手动非负偏置，构建面形误差向量 H ∈ R^M (nm)
%   2. 读取独立生成的驻留点集 (dwell_points_*.mat)，建立待求驻留时间向量 T ∈ R^N (s)
%   3. 结合去除函数 (tif_*.mat)，通过 griddedInterpolant + 空间邻域裁剪构建稀疏去除矩阵 F ∈ R^(M×N) (nm/s)
%      三类数据的网格无需重合，F(:, j) 即为第 j 个驻留点的去除函数在面形误差控制点上的插值映射
%   4. 采用带空间平滑正则与阻尼的非负凸优化（FISTA 加速近端梯度法 + 自适应重启）求解：
%          min_{T >= t_min}  0.5 * ||F*T - H||_2^2 + 0.5*lambda0*||T||_2^2 + 0.5*lambda1*||L*T||_2^2
%
% 输出变量（同时可选保存为 .mat 文件供后续轨迹生成脚本使用）：
%   T_vec       : N × 1 double 列向量，各驻留点最优驻留时间（单位：s）
%   T_grid      : 若驻留点为规则网格，则为 ny_s × nx_s 二维驻留时间矩阵（域外为 0，单位：s）；否则为空 []
%   x_stay_vec, y_stay_vec : N × 1 驻留点坐标（mm）
%   H_target, H_pred, H_res: M × 1 目标去除量、仿真实际去除量、残余面形误差（nm）
%   Z_res_grid  : 还原到面形网格尺寸的残余误差二维矩阵（nm，控制区外为 NaN）
%   dwell_info  : 完整统计信息结构体（总时长、收敛率、速度极值、正则参数、耗时等）

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end

% --- 1) 三个标准输入文件（留空 '' 时弹出选择框） ---
surface_file      = 'surface_origion2_step0p2mm.mat';
tif_file          = 'v2tif_re150_ro362.1_step0p05mm.mat';
dwell_points_file = 'dwell_points_plane_circle_raster_R25mm_d1mm_s1mm_rf0p5mm.mat';

% --- 2) 面形误差向量 H 设置 ---
% 参数含义：选定你的加工范围，仅在指定圆内建立 F*T = H 方程
% 当驻留点的覆盖的范围大于ctrl_radius时，相当于进行延拓
% 留空 [] 表示使用面形文件中的全部 valid_mask 有效点；
ctrl_radius_mm = 20;

% 核心评价口径半径 (mm)：仅用于额外汇报核心口径（如 80% 口径 R=20mm）的 PV/RMS 收敛率
eval_radius_mm = 20.0;

% 手动非负去除量偏置 (nm)：
%   H_target = h0 - min(h0) + h_offset_nm
%   设为 0 表示将初始面形最低点抬升至 0 nm；设正值（如 200）表示额外叠加均匀去除余量
h_offset_nm = 150.0;

% --- 3) 去除矩阵 F 构建设置 ---
tif_interp_method = 'linear';  % 去除函数插值方式：'linear'（推荐，高速无过冲）/ 'makima' / 'cubic'
enable_cell_avg   = false;     % 控制点很粗（如 >=1.5mm）时可设为 true 做控制单元等效盒式预滤波

% --- 4) FISTA 求解与正则化参数 ---
t_min_s = 0.1;                 % 驻留时间下界 (s)：0 = 仅非负；若限制最大速度 v_max，可设为 step/v_max
t_max_s = Inf;                 % 驻留时间上界 (s)：默认 Inf 不限制

% 无量纲相对正则权重（自动按矩阵谱范数归一化，更换步长/单位时物理平滑强度保持一致）：
reg_smooth_rel = 1e-3;         % 空间一阶平滑正则权重（越大驻留时间越光滑，典型范围 1e-5 ~ 1e-2）
reg_damp_rel   = 1e-6;         % Tikhonov 阻尼权重（抑制病态振荡，典型范围 1e-7 ~ 1e-4）

max_iter       = 2000;         % 最大迭代次数
tol_rel_step   = 1e-6;         % 相对步长收敛阈值 ||T_k - T_{k-1}|| / ||T_k||
eval_interval  = 10;           % 每隔多少步记录一次收敛历史

% --- 5) 输出保存与绘图选项 ---
save_mat_file = true;
output_dir    = script_dir;
output_prefix = '';            % 留空 '' 自动按面形名和驻留点参数命名
show_plots    = true;

%% ========================== 2. 加载三类输入数据 ==========================
t_all_start = tic;

surface_path = resolveMatPath(surface_file, script_dir, '选择预处理后的面形 .mat 文件');
tif_path     = resolveMatPath(tif_file,     script_dir, '选择去除函数 TIF .mat 文件');
pts_path     = resolveMatPath(dwell_points_file, ...
    {fullfile(script_dir, 'dwell_points_generation'), script_dir}, '选择驻留点 .mat 文件');

S_surf = load(surface_path);
S_tif  = load(tif_path);
S_pts  = load(pts_path);

assert(isfield(S_surf, 'Z_surf') && isfield(S_surf, 'x_surf') && isfield(S_surf, 'y_surf'), ...
    '面形文件缺少 Z_surf / x_surf / y_surf 变量');
assert(isfield(S_tif, 'R_tif') && isfield(S_tif, 'x_tif') && isfield(S_tif, 'y_tif'), ...
    'TIF 文件缺少 R_tif / x_tif / y_tif 变量');
assert(isfield(S_pts, 'x_stay_vec') && isfield(S_pts, 'y_stay_vec'), ...
    '驻留点文件缺少 x_stay_vec / y_stay_vec 变量');

Z_surf = double(S_surf.Z_surf);
x_surf = double(S_surf.x_surf(:).');
y_surf = double(S_surf.y_surf(:).');
if isfield(S_surf, 'valid_mask')
    valid_mask = logical(S_surf.valid_mask) & ~isnan(Z_surf);
else
    valid_mask = ~isnan(Z_surf);
end

R_tif = double(S_tif.R_tif);
x_tif = double(S_tif.x_tif(:).');
y_tif = double(S_tif.y_tif(:).');

x_stay_vec = double(S_pts.x_stay_vec(:));
y_stay_vec = double(S_pts.y_stay_vec(:));
stay_grid  = S_pts.stay_grid;
stay_info  = S_pts.stay_info;

assert(h_offset_nm >= 0, 'h_offset_nm 必须 >= 0');
assert(t_min_s >= 0 && t_max_s > t_min_s, '约束边界必须满足 0 <= t_min_s < t_max_s');

fprintf('================== 加载输入数据 ==================\n');
fprintf('  面形文件   : %s  (网格 %d×%d, 有效点 %d)\n', surface_path, size(Z_surf,1), size(Z_surf,2), nnz(valid_mask));
fprintf('  TIF 文件   : %s  (网格 %d×%d, 峰值 %.2f nm/s)\n', tif_path, size(R_tif,1), size(R_tif,2), max(R_tif(:)));
fprintf('  驻留点文件 : %s  (点数 N=%d, 模式=%s)\n', pts_path, numel(x_stay_vec), stay_info.pattern_mode);

%% ========================== 3. 第一步：构建面形误差向量 H ==========================
[X_surf, Y_surf] = meshgrid(x_surf, y_surf);
R_surf = hypot(X_surf, Y_surf);

if isempty(ctrl_radius_mm)
    ctrl_mask = valid_mask;
else
    ctrl_mask = valid_mask & (R_surf <= ctrl_radius_mm + 1e-12);
end

ctrl_linear_idx = find(ctrl_mask);
M = numel(ctrl_linear_idx);
assert(M > 0, '控制点数量 M=0，请检查 ctrl_radius_mm 与 valid_mask！');

x_ctrl = X_surf(ctrl_linear_idx);
y_ctrl = Y_surf(ctrl_linear_idx);
h0_nm  = Z_surf(ctrl_linear_idx);

% 手动固定非负去除量偏置
h0_min_nm = min(h0_nm);
piston_shift_nm = -h0_min_nm + h_offset_nm;
H_target = h0_nm + piston_shift_nm; % 列向量 M × 1，单位 nm，保证 >= h_offset_nm >= 0

% 核心评价口径掩膜（相对于控制点向量 H 的索引）
eval_idx_vec = hypot(x_ctrl, y_ctrl) <= (eval_radius_mm + 1e-12);

%% ========================== 4. 第二步：确认驻留点与构造平滑矩阵 L ==========================
N = numel(x_stay_vec);
assert(N > 0, '驻留点数 N=0！');

% 构造一阶空间差分稀疏矩阵 L（用于惩罚相邻驻留点时间跳变）
L_smooth = buildSmoothnessMatrix(x_stay_vec, y_stay_vec, stay_grid, stay_info.nominal_step_mm);

%% ========================== 5. 第三步：高速构建稀疏去除矩阵 F (M × N) ==========================
t_build_start = tic;

% 可选：若控制点步长较粗，先对 R_tif 做等效控制单元尺寸的盒式平均预滤波
R_tif_work = R_tif;
if enable_cell_avg && numel(x_surf) >= 2 && numel(x_tif) >= 2
    ctrl_dx = abs(x_surf(2) - x_surf(1));
    tif_dx  = abs(x_tif(2) - x_tif(1));
    win = max(1, round(ctrl_dx / tif_dx));
    if win > 1
        k_box = ones(1, win) / win;
        R_tif_work = conv2(conv2(R_tif_work, k_box, 'same'), k_box', 'same');
    end
end

F = buildRemovalMatrixSparse(x_ctrl, y_ctrl, x_stay_vec, y_stay_vec, ...
    x_tif, y_tif, R_tif_work, tif_interp_method);
t_build_s = toc(t_build_start);

nnz_F = nnz(F);
density_pct = nnz_F / (double(M) * double(N)) * 100;
fprintf('\n================== 去除矩阵 F 构建完成 ==================\n');
fprintf('  矩阵维度   : M=%d (控制点) × N=%d (驻留点)\n', M, N);
fprintf('  稀疏统计   : 非零元 %d (稠密度 %.2f%%) | 构建耗时: %.3f s\n', nnz_F, density_pct, t_build_s);

%% ========================== 6. 第四步：FISTA 求解带正则非负最小二乘 ==========================
t_solve_start = tic;

% 6.1 用幂迭代自动估算 F'*F 与 L'*L 的最大特征值，实现无量纲正则化与自动步长
s_F = estimateMaxEigAtA(F, 20);
if ~isempty(L_smooth) && nnz(L_smooth) > 0
    s_L = estimateMaxEigAtA(L_smooth, 15);
else
    s_L = 1.0;
end

lambda0 = reg_damp_rel   * s_F;
lambda1 = reg_smooth_rel * (s_F / max(s_L, eps));

% 目标梯度总 Lipschitz 常数（乘 1.03 安全系数保证单调收敛稳定性）
L_lip = estimateTotalLipschitz(F, L_smooth, lambda0, lambda1, 20) * 1.03;
step_alpha = 1.0 / L_lip;

% 6.2 体积匹配热启动初值：用均匀驻留时间匹配总目标去除量
row_sum_F = full(sum(F, 2));
denom_init = sum(row_sum_F);
if denom_init > 0
    t_init_val = sum(H_target) / denom_init;
else
    t_init_val = 0.0;
end
t_init_val = min(max(t_init_val, t_min_s), t_max_s);
T_vec = repmat(t_init_val, N, 1);

% 6.3 FISTA 主循环（含 O'Donoghue-Candes 梯度型自适应重启）
y_vec = T_vec;
tk    = 1.0;
FT    = F';
has_L = (lambda1 > 0) && ~isempty(L_smooth) && (nnz(L_smooth) > 0);
if has_L
    LT = L_smooth';
end

n_hist_max = ceil(max_iter / eval_interval) + 2;
hist_iter  = zeros(n_hist_max, 1);
hist_rms_all  = zeros(n_hist_max, 1);
hist_rms_eval = zeros(n_hist_max, 1);
hist_obj   = zeros(n_hist_max, 1);
hist_cnt   = 0;

restart_cnt = 0;
converged   = false;
iter_used   = max_iter;

for iter = 1:max_iter
    % 计算梯度 grad = F'*(F*y - H) + lambda0*y + lambda1*(L'*(L*y))
    res_y = F * y_vec - H_target;
    grad  = FT * res_y;
    if lambda0 > 0
        grad = grad + lambda0 * y_vec;
    end
    if has_L
        grad = grad + lambda1 * (LT * (L_smooth * y_vec));
    end

    % 近端投影步（盒约束 [t_min_s, t_max_s]）
    T_new = min(max(y_vec - step_alpha * grad, t_min_s), t_max_s);

    diff_T = T_new - T_vec;
    % 梯度型自适应重启条件：(y - T_new)' * (T_new - T) > 0
    if ((y_vec - T_new)' * diff_T) > 0
        tk = 1.0;
        y_vec = T_new;
        restart_cnt = restart_cnt + 1;
    else
        tk_new = 0.5 * (1.0 + sqrt(1.0 + 4.0 * tk * tk));
        y_vec  = T_new + ((tk - 1.0) / tk_new) * diff_T;
        tk     = tk_new;
    end

    rel_step = norm(diff_T) / max(norm(T_new), 1e-12);
    T_vec = T_new;

    if iter == 1 || mod(iter, eval_interval) == 0 || rel_step < tol_rel_step || iter == max_iter
        res_now = H_target - F * T_vec;
        obj_now = 0.5 * (res_now' * res_now) + 0.5 * lambda0 * (T_vec' * T_vec);
        if has_L
            LT_now = L_smooth * T_vec;
            obj_now = obj_now + 0.5 * lambda1 * (LT_now' * LT_now);
        end
        hist_cnt = hist_cnt + 1;
        hist_iter(hist_cnt)     = iter;
        hist_rms_all(hist_cnt)  = sqrt(mean(res_now .^ 2));
        if any(eval_idx_vec)
            hist_rms_eval(hist_cnt) = sqrt(mean(res_now(eval_idx_vec) .^ 2));
        else
            hist_rms_eval(hist_cnt) = NaN;
        end
        hist_obj(hist_cnt) = obj_now;
    end

    if iter >= 20 && rel_step < tol_rel_step
        converged = true;
        iter_used = iter;
        break;
    end
end

hist_iter     = hist_iter(1:hist_cnt);
hist_rms_all  = hist_rms_all(1:hist_cnt);
hist_rms_eval = hist_rms_eval(1:hist_cnt);
hist_obj      = hist_obj(1:hist_cnt);

t_solve_s = toc(t_solve_start);
t_total_compute_s = toc(t_all_start);

%% ========================== 7. 误差评价与物理一致性校验 ==========================
H_pred = F * T_vec;
H_res  = H_target - H_pred;

% 去平面后的残余面形（评估真实光学修形精度）
H_res_detrend = removePlaneVec(x_ctrl, y_ctrl, H_res);

% 全有效控制区指标
init_pv_all   = max(h0_nm) - min(h0_nm);
init_rms_all  = sqrt(mean(h0_nm .^ 2));
res_pv_all    = max(H_res) - min(H_res);
res_rms_all   = sqrt(mean(H_res .^ 2));
res_dt_pv_all = max(H_res_detrend) - min(H_res_detrend);
res_dt_rms_all = sqrt(mean(H_res_detrend .^ 2));
conv_all_pct  = (1 - res_dt_rms_all / max(init_rms_all, eps)) * 100;

% 核心评价口径指标（如 R <= 20 mm）
if any(eval_idx_vec)
    h0_eval = removePlaneVec(x_ctrl(eval_idx_vec), y_ctrl(eval_idx_vec), h0_nm(eval_idx_vec));
    hr_eval = H_res(eval_idx_vec);
    hr_eval_dt = removePlaneVec(x_ctrl(eval_idx_vec), y_ctrl(eval_idx_vec), hr_eval);

    init_pv_eval   = max(h0_eval) - min(h0_eval);
    init_rms_eval  = sqrt(mean(h0_eval .^ 2));
    res_pv_eval    = max(hr_eval) - min(hr_eval);
    res_rms_eval   = sqrt(mean(hr_eval .^ 2));
    res_dt_pv_eval = max(hr_eval_dt) - min(hr_eval_dt);
    res_dt_rms_eval = sqrt(mean(hr_eval_dt .^ 2));
    conv_eval_pct  = (1 - res_dt_rms_eval / max(init_rms_eval, eps)) * 100;
else
    init_pv_eval = NaN; init_rms_eval = NaN;
    res_pv_eval  = NaN; res_rms_eval  = NaN;
    res_dt_pv_eval = NaN; res_dt_rms_eval = NaN; conv_eval_pct = NaN;
end

% 驻留时间与等效进给速度统计
T_total_s   = sum(T_vec);
T_total_min = T_total_s / 60.0;
T_min_val   = min(T_vec);
T_med_val   = median(T_vec);
T_max_val   = max(T_vec);
nz_T = T_vec > 1e-6;
if any(nz_T)
    v_equiv = stay_info.nominal_step_mm ./ T_vec(nz_T);
    v_med = median(v_equiv);
    v_p95 = prctileCompat(v_equiv, 95);
    v_max = max(v_equiv);
else
    v_med = 0; v_p95 = 0; v_max = 0;
end

% 理论体积时间快速核验
ctrl_dx = abs(x_surf(2) - x_surf(1));
ctrl_dy = abs(y_surf(2) - y_surf(1));
V_target_mm3 = sum(H_target) * 1e-6 * ctrl_dx * ctrl_dy;
tif_dx = abs(x_tif(2) - x_tif(1));
tif_dy = abs(y_tif(2) - y_tif(1));
V_rate_mm3_s = sum(R_tif(:)) * 1e-6 * tif_dx * tif_dy;
T_theory_min = (V_target_mm3 / max(V_rate_mm3_s, eps)) / 60.0;

% 还原到二维网格（用于绘图与后续保存）
Z_target_grid = nan(size(Z_surf)); Z_target_grid(ctrl_linear_idx) = H_target;
Z_pred_grid   = nan(size(Z_surf)); Z_pred_grid(ctrl_linear_idx)   = H_pred;
Z_res_grid    = nan(size(Z_surf)); Z_res_grid(ctrl_linear_idx)    = H_res;

if stay_grid.is_grid
    T_grid = zeros(stay_grid.grid_size);
    T_grid(stay_grid.linear_idx) = T_vec;
    x_stay_grid = stay_grid.x_vec;
    y_stay_grid = stay_grid.y_vec;
else
    T_grid = [];
    x_stay_grid = [];
    y_stay_grid = [];
end

% 打印完整报告
fprintf('\n================== FISTA 驻留时间求解汇总 ==================\n');
fprintf('  迭代状态     : 迭代 %d/%d 步 (收敛=%d, 重启=%d 次) | 求解耗时: %.3f s (总耗时 %.3f s)\n', ...
    iter_used, max_iter, converged, restart_cnt, t_solve_s, t_total_compute_s);
fprintf('  正则化参数   : reg_smooth_rel=%.2e (lambda1=%.3e) | reg_damp_rel=%.2e (lambda0=%.3e)\n', ...
    reg_smooth_rel, lambda1, reg_damp_rel, lambda0);
fprintf('  偏置设置     : h_offset=%.1f nm (实际抬升 +%.1f nm, 目标去除范围 [%.1f, %.1f] nm)\n', ...
    h_offset_nm, piston_shift_nm, min(H_target), max(H_target));
fprintf('  总加工时间   : %.1f s (%.2f min)  [体积法理论估算 %.2f min]\n', ...
    T_total_s, T_total_min, T_theory_min);
fprintf('  单点驻留时间 : min=%.4f s | median=%.3f s | max=%.3f s (下界=%.3f s)\n', ...
    T_min_val, T_med_val, T_max_val, t_min_s);
fprintf('  等效进给速度 : median=%.3f mm/s | P95=%.3f mm/s | max(非零点)=%.3f mm/s\n', ...
    v_med, v_p95, v_max);
fprintf('  ------------------------------------------------------------\n');
fprintf('  [全有效控制区 M=%d]\n', M);
fprintf('    初始面形       : PV = %7.2f nm | RMS = %6.2f nm\n', init_pv_all, init_rms_all);
fprintf('    直接残差       : PV = %7.2f nm | RMS = %6.2f nm\n', res_pv_all, res_rms_all);
fprintf('    残差(去平面后) : PV = %7.2f nm | RMS = %6.2f nm  (RMS 收敛率 %.2f%%)\n', ...
    res_dt_pv_all, res_dt_rms_all, conv_all_pct);
if any(eval_idx_vec)
    fprintf('  [核心评价口径 R<=%.1f mm, 点数=%d]\n', eval_radius_mm, nnz(eval_idx_vec));
    fprintf('    初始面形(去面) : PV = %7.2f nm | RMS = %6.2f nm\n', init_pv_eval, init_rms_eval);
    fprintf('    直接残差       : PV = %7.2f nm | RMS = %6.2f nm\n', res_pv_eval, res_rms_eval);
    fprintf('    残差(去平面后) : PV = %7.2f nm | RMS = %6.2f nm  (RMS 收敛率 %.2f%%)\n', ...
        res_dt_pv_eval, res_dt_rms_eval, conv_eval_pct);
end
fprintf('============================================================\n');

%% ========================== 8. 打包保存 .mat ==========================
dwell_info = struct();
dwell_info.unit_time          = 's';
dwell_info.unit_height        = 'nm';
dwell_info.solver             = 'FISTA_NNLS_Smooth';
dwell_info.M_ctrl             = M;
dwell_info.N_stay             = N;
dwell_info.nnz_F              = nnz_F;
dwell_info.ctrl_radius_mm     = ctrl_radius_mm;
dwell_info.eval_radius_mm     = eval_radius_mm;
dwell_info.h_offset_nm        = h_offset_nm;
dwell_info.piston_shift_nm    = piston_shift_nm;
dwell_info.t_min_s            = t_min_s;
dwell_info.t_max_s            = t_max_s;
dwell_info.reg_smooth_rel     = reg_smooth_rel;
dwell_info.reg_damp_rel       = reg_damp_rel;
dwell_info.lambda0            = lambda0;
dwell_info.lambda1            = lambda1;
dwell_info.iter_used          = iter_used;
dwell_info.converged          = converged;
dwell_info.restart_cnt        = restart_cnt;
dwell_info.time_build_F_s     = t_build_s;
dwell_info.time_solve_s       = t_solve_s;
dwell_info.T_total_s          = T_total_s;
dwell_info.T_total_min        = T_total_min;
dwell_info.T_theory_min       = T_theory_min;
dwell_info.T_min_s            = T_min_val;
dwell_info.T_median_s         = T_med_val;
dwell_info.T_max_s            = T_max_val;
dwell_info.init_rms_all_nm    = init_rms_all;
dwell_info.res_rms_all_nm     = res_rms_all;
dwell_info.res_dt_rms_all_nm  = res_dt_rms_all;
dwell_info.conv_all_pct       = conv_all_pct;
dwell_info.init_rms_eval_nm   = init_rms_eval;
dwell_info.res_rms_eval_nm    = res_rms_eval;
dwell_info.res_dt_rms_eval_nm = res_dt_rms_eval;
dwell_info.conv_eval_pct      = conv_eval_pct;
dwell_info.surface_file       = surface_path;
dwell_info.tif_file           = tif_path;
dwell_info.dwell_points_file  = pts_path;
dwell_info.stay_info          = stay_info;
dwell_info.created_at         = datestr(now, 'yyyy-mm-dd HH:MM:SS');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        [~, s_name, ~] = fileparts(surface_path);
        r_str = strrep(sprintf('%.4g', stay_info.stay_radius_mm), '.', 'p');
        st_str = strrep(sprintf('%.4g', stay_info.nominal_step_mm), '.', 'p');
        output_prefix = sprintf('dwell_result_%s_R%smm_stay%smm', s_name, r_str, st_str);
    end
    out_filepath = fullfile(output_dir, [output_prefix, '.mat']);
    save_vars = {'T_vec', 'T_grid', 'x_stay_vec', 'y_stay_vec', ...
        'x_stay_grid', 'y_stay_grid', 'stay_grid', ...
        'x_ctrl', 'y_ctrl', 'H_target', 'H_pred', 'H_res', 'H_res_detrend', ...
        'x_surf', 'y_surf', 'Z_target_grid', 'Z_pred_grid', 'Z_res_grid', 'dwell_info'};
    if isfield(S_pts, 'path_geom')
        path_geom = S_pts.path_geom;
        save_vars{end + 1} = 'path_geom';
    end
    if isfield(S_pts, 'path_samples')
        path_samples = S_pts.path_samples;
        save_vars{end + 1} = 'path_samples';
    end
    save(out_filepath, save_vars{:});
    fprintf('已保存驻留时间结果文件: %s\n', out_filepath);
end

%% ========================== 9. 2×3 综合诊断可视化 ==========================
if show_plots
    fig = figure('Name', '驻留时间求解诊断 (FISTA)', 'Color', 'w', 'Position', [50, 50, 1400, 780]);
    tl = tiledlayout(fig, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('驻留时间求解结果 [总时长 %.2f min | 核心R<=%.0fmm RMS: %.1f -> %.2f nm (收敛 %.1f%%)]', ...
        T_total_min, eval_radius_mm, init_rms_eval, res_dt_rms_eval, conv_eval_pct), 'FontWeight', 'bold');

    q_clim = [min(H_target), max(H_target)];
    th_c = linspace(0, 2*pi, 361);

    % (1,1) 目标去除量 H_target
    nexttile(tl);
    plotSurfMap(x_surf, y_surf, Z_target_grid, q_clim, '去除量 (nm)');
    title(sprintf('目标去除量 H\nPV=%.1f nm, 范围=[%.0f, %.0f]', max(H_target)-min(H_target), q_clim(1), q_clim(2)));

    % (1,2) 仿真实际去除量 F*T
    nexttile(tl);
    plotSurfMap(x_surf, y_surf, Z_pred_grid, q_clim, '去除量 (nm)');
    title(sprintf('仿真去除量 F·T\nPV=%.1f nm', max(H_pred)-min(H_pred)));

    % (1,3) 残余误差 H - F*T
    nexttile(tl);
    res_lim = max(5, prctileCompat(abs(H_res), 98));
    plotSurfMap(x_surf, y_surf, Z_res_grid, [-res_lim, res_lim], '残余误差 (nm)');
    hold on;
    plot(eval_radius_mm * cos(th_c), eval_radius_mm * sin(th_c), 'w--', 'LineWidth', 1.2);
    hold off;
    title(sprintf('残余误差 H - F·T\n全区RMS=%.1f nm | R<=%.0fmm RMS=%.2f nm', ...
        res_rms_all, eval_radius_mm, res_rms_eval));

    % (2,1) 驻留时间分布 T (s)
    nexttile(tl);
    if stay_grid.is_grid
        T_disp = nan(size(T_grid));
        T_disp(stay_grid.linear_idx) = T_vec;
        plotSurfMap(x_stay_grid, y_stay_grid, T_disp, [min(T_vec), max(T_vec)], '驻留时间 (s)');
    else
        scatter(x_stay_vec, y_stay_vec, 18, T_vec, 'filled');
        axis equal tight; colormap(gca, jet); cb = colorbar; ylabel(cb, '驻留时间 (s)');
        xlabel('X (mm)'); ylabel('Y (mm)');
    end
    title(sprintf('驻留时间分布 T (总计 %.2f min)\nmin=%.3f s, med=%.2f s, max=%.2f s', ...
        T_total_min, T_min_val, T_med_val, T_max_val));

    % (2,2) 等效单步进给速度分布 (mm/s)
    nexttile(tl);
    v_vec_plot = nan(N, 1);
    v_vec_plot(nz_T) = stay_info.nominal_step_mm ./ T_vec(nz_T);
    v_cap = max(0.1, prctileCompat(v_vec_plot(nz_T), 98));
    if stay_grid.is_grid
        V_disp = nan(size(T_grid));
        V_disp(stay_grid.linear_idx) = v_vec_plot;
        plotSurfMap(x_stay_grid, y_stay_grid, V_disp, [0, v_cap], '速度 (mm/s)');
    else
        scatter(x_stay_vec, y_stay_vec, 18, v_vec_plot, 'filled');
        axis equal tight; colormap(gca, jet); clim([0, v_cap]); cb = colorbar; ylabel(cb, '速度 (mm/s)');
        xlabel('X (mm)'); ylabel('Y (mm)');
    end
    title(sprintf('等效进给速度 (步长 %.2f mm)\nmed=%.2f mm/s, P95=%.2f mm/s', ...
        stay_info.nominal_step_mm, v_med, v_p95));

    % (2,3) FISTA 收敛曲线
    nexttile(tl);
    semilogy(hist_iter, hist_rms_all, 'b-', 'LineWidth', 1.8, 'DisplayName', '全控制区 RMS');
    hold on;
    if any(eval_idx_vec)
        semilogy(hist_iter, hist_rms_eval, 'r-', 'LineWidth', 1.8, ...
            'DisplayName', sprintf('核心 R<=%.0fmm RMS', eval_radius_mm));
    end
    hold off;
    grid on; box on;
    xlabel('迭代步数'); ylabel('残余误差 RMS (nm)');
    title(sprintf('FISTA 收敛曲线 (耗时 %.2f s)', t_solve_s));
    legend('Location', 'northeast');
end

%% ========================== 本地辅助函数 ==========================

function fullpath = resolveMatPath(fname, default_dirs, dlg_title)
    if ischar(default_dirs) || isstring(default_dirs)
        search_dirs = {char(default_dirs)};
    else
        search_dirs = default_dirs;
    end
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

function F = buildRemovalMatrixSparse(x_ctrl, y_ctrl, x_stay, y_stay, x_tif, y_tif, R_tif, method)
    % 高速稀疏构建去除矩阵 F (M × N)：
    %   利用 griddedInterpolant + 控制点 X 排序二分裁剪 + 三元组一次性 sparse 装配
    M = numel(x_ctrl);
    N = numel(x_stay);

    % 确定 TIF 非零支集半宽，用于空间快速裁剪
    [Xt, Yt] = meshgrid(x_tif, y_tif);
    nz_t = R_tif > 0;
    rx_max = max(abs(Xt(nz_t))) + abs(x_tif(2) - x_tif(1));
    ry_max = max(abs(Yt(nz_t))) + abs(y_tif(2) - y_tif(1));

    use_method = lower(method);
    if strcmp(use_method, 'makima') && verLessThan('matlab', '9.7')
        use_method = 'cubic';
    end
    % R_tif 尺寸为 [ny_tif, nx_tif]，对应维度 {y_tif, x_tif}
    F_interp = griddedInterpolant({y_tif, x_tif}, R_tif, use_method, 'none');

    % 将控制点按 x_ctrl 升序排列，支持 O(log M) 区间定位
    [xc_sorted, sort_idx] = sort(x_ctrl);
    yc_sorted = y_ctrl(sort_idx);

    I_cell = cell(N, 1);
    J_cell = cell(N, 1);
    V_cell = cell(N, 1);

    for j = 1:N
        xs = x_stay(j);
        ys = y_stay(j);

        % 二分查找 x_ctrl ∈ [xs - rx_max, xs + rx_max]
        i1 = lowerBound(xc_sorted, xs - rx_max);
        i2 = upperBound(xc_sorted, xs + rx_max);
        if i1 > i2
            continue;
        end

        % 在小切片中筛选 y_ctrl ∈ [ys - ry_max, ys + ry_max]
        yc_sub = yc_sorted(i1:i2);
        in_y = (yc_sub >= ys - ry_max) & (yc_sub <= ys + ry_max);
        if ~any(in_y)
            continue;
        end

        local_idx = (i1 - 1) + find(in_y);
        dx = xc_sorted(local_idx) - xs;
        dy = yc_sorted(local_idx) - ys;

        vals = F_interp(dy, dx);
        keep = ~isnan(vals) & (vals > 0);
        if any(keep)
            rows = sort_idx(local_idx(keep));
            v_keep = vals(keep);
            I_cell{j} = rows;
            J_cell{j} = repmat(j, numel(rows), 1);
            V_cell{j} = v_keep;
        end
    end

    I_all = vertcat(I_cell{:});
    J_all = vertcat(J_cell{:});
    V_all = vertcat(V_cell{:});
    F = sparse(I_all, J_all, V_all, M, N);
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

function L = buildSmoothnessMatrix(x_stay, y_stay, stay_grid, nominal_step_mm)
    % 构造一阶空间梯度差分稀疏矩阵 L（支持规则网格和任意非网格点集）
    N = numel(x_stay);
    if N <= 1
        L = sparse(0, N);
        return;
    end

    if isstruct(stay_grid) && isfield(stay_grid, 'is_grid') && stay_grid.is_grid
        [ny, nx] = size(stay_grid.mask);
        id_map = zeros(ny, nx);
        id_map(stay_grid.linear_idx) = 1:N;

        % 水平相邻边 (dx)
        left_ids  = id_map(:, 1:nx-1);
        right_ids = id_map(:, 2:nx);
        valid_h   = (left_ids > 0) & (right_ids > 0);
        u_h = left_ids(valid_h);
        v_h = right_ids(valid_h);
        w_h = repmat(1.0 / stay_grid.step_x_mm, numel(u_h), 1);

        % 垂直相邻边 (dy)
        top_ids = id_map(1:ny-1, :);
        bot_ids = id_map(2:ny, :);
        valid_v = (top_ids > 0) & (bot_ids > 0);
        u_v = top_ids(valid_v);
        v_v = bot_ids(valid_v);
        w_v = repmat(1.0 / stay_grid.step_y_mm, numel(u_v), 1);

        u_all = [u_h; u_v];
        v_all = [v_h; v_v];
        w_all = [w_h; w_v];
    else
        % 通用非网格点集：按距离阈值连接近邻边
        r_conn = 1.45 * nominal_step_mm;
        u_cell = cell(N, 1);
        v_cell = cell(N, 1);
        w_cell = cell(N, 1);
        for i = 1:N-1
            dx = x_stay(i+1:N) - x_stay(i);
            dy = y_stay(i+1:N) - y_stay(i);
            d  = hypot(dx, dy);
            hit = find(d > 1e-9 & d <= r_conn);
            if ~isempty(hit)
                u_cell{i} = repmat(i, numel(hit), 1);
                v_cell{i} = i + hit;
                w_cell{i} = 1.0 ./ d(hit);
            end
        end
        u_all = vertcat(u_cell{:});
        v_all = vertcat(v_cell{:});
        w_all = vertcat(w_cell{:});
    end

    n_edges = numel(u_all);
    if n_edges == 0
        L = sparse(0, N);
        return;
    end
    rows = [(1:n_edges)'; (1:n_edges)'];
    cols = [u_all; v_all];
    vals = [w_all; -w_all];
    L = sparse(rows, cols, vals, n_edges, N);
end

function lam_max = estimateMaxEigAtA(A, n_iter)
    % 幂迭代估算 A'*A 的最大特征值
    n = size(A, 2);
    rng(0);
    v = randn(n, 1);
    v = v / norm(v);
    AT = A';
    lam_max = 0;
    for k = 1:n_iter
        w = AT * (A * v);
        nw = norm(w);
        if nw <= 0
            lam_max = 0;
            return;
        end
        lam_max = v' * w;
        v = w / nw;
    end
end

function L_lip = estimateTotalLipschitz(F, L_mat, lam0, lam1, n_iter)
    % 幂迭代估算 H_hess = F'*F + lam0*I + lam1*L'*L 的最大特征值
    n = size(F, 2);
    rng(1);
    v = randn(n, 1);
    v = v / norm(v);
    FT = F';
    has_L = (lam1 > 0) && ~isempty(L_mat) && (nnz(L_mat) > 0);
    if has_L, LT = L_mat'; end
    L_lip = 1.0;
    for k = 1:n_iter
        w = FT * (F * v) + lam0 * v;
        if has_L
            w = w + lam1 * (LT * (L_mat * v));
        end
        nw = norm(w);
        if nw <= 0
            L_lip = 1.0;
            return;
        end
        L_lip = v' * w;
        v = w / nw;
    end
end

function z_dt = removePlaneVec(x, y, z)
    A = [x(:), y(:), ones(numel(z), 1)];
    c = A \ z(:);
    z_dt = z(:) - A * c;
end

function val = prctileCompat(vec, p)
    % 不依赖 Statistics Toolbox 的百分位数计算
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

function plotSurfMap(x_vec, y_vec, Z_mat, c_lim, cb_label)
    hImg = imagesc(x_vec, y_vec, Z_mat);
    set(hImg, 'AlphaData', ~isnan(Z_mat));
    set(gca, 'YDir', 'normal', 'Color', [0.94 0.94 0.94]);
    axis equal tight;
    colormap(gca, jet);
    if ~isempty(c_lim) && all(isfinite(c_lim)) && c_lim(2) > c_lim(1)
        clim(c_lim);
    end
    cb = colorbar;
    ylabel(cb, cb_label);
    xlabel('X (mm)');
    ylabel('Y (mm)');
end
