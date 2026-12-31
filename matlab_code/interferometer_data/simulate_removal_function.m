%% 小磨头行星/偏心抛光去除函数（TIF）运动学仿真脚本
% 基于 Preston 方程: dZ/dt = K * p(x,y,t) * |v(x,y,t)|
%
% 功能特性：
%   1. 可自由调节核心工艺与装调参数：
%      - 聚氨酯抛光垫直径 (pad_diameter_mm)
%      - 公转偏心距 (eccentricity_mm)
%      - 聚氨酯抛光垫安装偏移量与初始方位角 (pad_offset_mm, pad_offset_phase_deg)
%      - 公转转速与自转转速 (rev_rpm, rot_rpm)，正负号表示转向
%      - 驻留时间列表 (dwell_times_s)，支持单时长或多时长同屏对比
%   2. 自动计算公自转转速共振拍频，预警可能引起偏心/椭圆/三角形/四边形畸变的慢拍频模态；
%   3. 支持多种抛光垫径向压强分布（均匀/赫兹/刚性压头边缘集中/环带/实测反演）及偏心引发的压强倾斜；
%   4. 支持复现控制器 tool_mgr.bas 中的自转步进电机梯度加速过程（100 rpm 起步，每 100 ms +20 rpm）；
%   5. 输出 2D 去除云图与等高线、径向剖面、方位角傅里叶谐波 (m1~m6) 定量分析、拍频衰减曲线与 3D 面形。

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
% --- 核心几何与安装参数 ---
pad_diameter_mm      = 10.0;   % 聚氨酯抛光垫直径 D (mm)，半径 Rp = D / 2
eccentricity_mm      = 3.0;    % 公转偏心距 e (mm)
pad_offset_mm        = 0.1;    % 聚氨酯抛光垫安装偏移量 delta (mm)，0 = 理想完全同心
pad_offset_phase_deg = 0.0;    % 抛光垫偏心初始方位角 (deg)，仅影响多边形图案旋转朝向

% --- 电机转速与转向参数 ---
% 转向约定（工件坐标系下）：正负号相同 = 同向公自转，正负号相反 = 反向公自转
% 注：根据 20261230 实测数据反演，控制器指令 rev=+150, rot=+301 对应物理反向公自转 (150 vs -301)
rev_rpm        = 150.0;        % 公转转速 n1 (rpm)
rot_rpm        = -301.0;       % 自转转速 n2 (rpm)（可改为 -353 等测试消三角效果）
rot_speed_mode = 'absolute';   % 'absolute' = 工件坐标系绝对自转转速（默认，独立/同步带驱动）
                               % 'relative' = 相对公转偏心臂的转速（电机随公转架旋转，n_abs = rev + rot）

% --- 驻留时间与载荷参数 ---
dwell_times_s  = [30, 60, 90]; % 仿真驻留时长 (s)，可填单个如 30 或多个如 [30, 60, 90]
normal_force_N = 5.0;          % 法向抛光力 Fz (N)
preston_k      = 1.22;         % 标定等效 Preston 系数 [nm / (MPa * mm/s * s)]（按 20261230 实测去除体积标定，不影响形状与谐波占比）

% --- 抛光垫接触压强模型与控制器加速细节 ---
% pressure_model 可选：
%   'uniform'      - 均匀压强分布（标准理论模型，推荐通用参数扫描）
%   'hertzian'     - 赫兹/中心集中型 p ~ sqrt(1 - (rho/Rp)^2)
%   'boussinesq'   - 刚性平头边缘集中型 p ~ 1 / sqrt(1 - 0.9*(rho/Rp)^2)
%   'annular'      - 环带/中间偏软型（接近实测 Ø10mm 聚氨酯垫反演特征，中心尖峰显著）
%   'measured_fit' - 从同目录 data/20261230/spot_60s.dat 自动反演实测压强分布（无文件时自动回退 annular）
pressure_model = 'uniform';

% 抛光垫固定压强倾斜（可选）：
%   auto_moment_tilt = true 时，按偏心安装引起的力矩平衡自动估算倾斜系数 gamma = -moment_tilt_ratio * min(1, 4*delta/Rp)
%   auto_moment_tilt = false 时，直接采用手动指定的 pad_tilt_gamma（0 = 不叠加倾斜，范围 [-1, 1]）
auto_moment_tilt  = false;
moment_tilt_ratio = 0.7;
pad_tilt_gamma    = 0.0;

% 是否模拟控制器 tool_mgr.bas 中的自转梯度加速（tool_wait_ready=0 时，100 rpm 起步，每 100 ms +20 rpm）
enable_stepper_ramp = true;
ramp_start_rpm      = 100.0;
ramp_step_rpm       = 20.0;
ramp_interval_s     = 0.1;
ramp_enable_delay_s = 0.011;   % 使能 10ms + 方向 1ms

% --- 仿真网格、时间步长与显示配置 ---
grid_step_mm       = 0.1;      % 空间网格步长 (mm)，0.1 mm 兼顾精度与速度（精细可设 0.05）
steps_per_fast_rev = 40;       % 较快一轴每转时间步数（>=36 可保证高阶谐波无混叠）
plot_3d_index      = 1;        % 第 3 幅图（3D 去除形貌）展示 dwell_times_s 中的第几个时长（0 = 不画 3D）
save_figures       = false;    % 是否将仿真图自动保存为 PNG 到当前脚本目录

%% ========================== 2. 参数校验与共振拍频预诊断 ==========================
assert(pad_diameter_mm > 0, '抛光垫直径 pad_diameter_mm 必须 > 0');
assert(eccentricity_mm >= 0, '公转偏心距 eccentricity_mm 不能为负');
assert(pad_offset_mm >= 0, '抛光垫安装偏移量 pad_offset_mm 不能为负');
assert(normal_force_N > 0, '法向力 normal_force_N 必须 > 0');
assert(~isempty(dwell_times_s) && all(dwell_times_s > 0), 'dwell_times_s 必须为正数');

Rp = pad_diameter_mm / 2.0;
e  = eccentricity_mm;
delta = pad_offset_mm;

dwell_times_s = sort(unique(dwell_times_s(:).'));
n_times = numel(dwell_times_s);
T_max = dwell_times_s(end);

switch lower(rot_speed_mode)
    case 'absolute'
        n_abs_steady = rot_rpm;
    case 'relative'
        n_abs_steady = rev_rpm + rot_rpm;
    otherwise
        error('rot_speed_mode 仅支持 ''absolute'' 或 ''relative''');
end
n_rel_steady = n_abs_steady - rev_rpm;

% 计算 n=1 偏心对工件方位谐波 m=1..6 的拍频: dn_m = min(|(m-1)*n1 + n_abs|, |(m+1)*n1 - n_abs|)
m_orders = 1:6;
dn_m = zeros(size(m_orders));
for idx = 1:numel(m_orders)
    m = m_orders(idx);
    dn_m(idx) = min(abs((m - 1) * rev_rpm + n_abs_steady), ...
                    abs((m + 1) * rev_rpm - n_abs_steady));
end
[dn_min, idx_dom] = min(dn_m);
m_dom = m_orders(idx_dom);
if dn_min > 1e-9
    T_beat_dom = 60.0 / dn_min;
else
    T_beat_dom = inf;
end

% 确定有效压强倾斜系数 gamma
if auto_moment_tilt && delta > 0
    gamma_eff = -moment_tilt_ratio * min(1.0, 4.0 * delta / Rp);
else
    gamma_eff = max(-1.0, min(1.0, pad_tilt_gamma));
end

fprintf('======================================================================\n');
fprintf('小磨头去除函数仿真参数摘要\n');
fprintf('======================================================================\n');
fprintf('  抛光垫直径 D = %.2f mm (Rp = %.2f mm) | 公转偏心距 e = %.2f mm\n', ...
    pad_diameter_mm, Rp, e);
fprintf('  抛光垫安装偏移 delta = %.3f mm (初始角 %.1f°) | 理论最大斑半径 = %.2f mm\n', ...
    delta, pad_offset_phase_deg, Rp + e + delta);
fprintf('  公转转速 n1 = %+.2f rpm | 自转设定 = %+.2f rpm (%s)\n', ...
    rev_rpm, rot_rpm, rot_speed_mode);
fprintf('  工件系绝对自转 n_abs = %+.2f rpm | 相对公转臂 n_rel = %+.2f rpm\n', ...
    n_abs_steady, n_rel_steady);
if rev_rpm ~= 0
    fprintf('  绝对速比 n_abs/n1 = %+.4f | 相对速比 n_rel/n1 = %+.4f\n', ...
        n_abs_steady / rev_rpm, n_rel_steady / rev_rpm);
end
fprintf('  压强模型 = %s | 压强倾斜 gamma = %+.3f | 步进加速仿真 = %d\n', ...
    pressure_model, gamma_eff, enable_stepper_ramp);
fprintf('  驻留时长列表 = [%s] s\n', num2str(dwell_times_s, '%.1f '));
fprintf('----------------------------------------------------------------------\n');
fprintf('一阶偏心 (n=1) 方位谐波拍频诊断 (m=1:偏心, m=2:椭圆, m=3:三角, m=4:四方):\n');
for idx = 1:numel(m_orders)
    m = m_orders(idx);
    if dn_m(idx) > 1e-9
        tb = 60.0 / dn_m(idx);
        fprintf('  m=%d : 拍频 = %6.2f rpm | 完整抵消周期 = %7.2f s\n', m, dn_m(idx), tb);
    else
        fprintf('  m=%d : 拍频 =   0.00 rpm | 完整抵消周期 =     Inf s [严格共振锁定!]\n', m);
    end
end
if isinf(T_beat_dom)
    fprintf('  [警告] m=%d 谐波处于严格整数比共振锁定，任何驻留时间均无法平均消除！\n', m_dom);
elseif T_beat_dom > 5.0
    fprintf('  [提示] 最慢拍频模态为 m=%d（周期 %.2f s）：在非 %.2f s 整数倍的驻留时间下将呈现明显 %d 叶畸变！\n', ...
        m_dom, T_beat_dom, T_beat_dom, m_dom);
else
    fprintf('  [良好] 最慢拍频周期仅 %.2f s (m=%d)，在常见驻留时间下可充分平均为近似正圆。\n', ...
        T_beat_dom, m_dom);
end
fprintf('======================================================================\n');

%% ========================== 3. 构建压强查找表 (LUT) ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
addpath(script_dir);

n_lut = 1001;
rho_norm_lut = linspace(0.0, 1.0, n_lut); % rho / Rp
p_lut_raw = buildRadialPressureLUT(pressure_model, rho_norm_lut, script_dir);

% 按面积积分严格归一化，使得在半径 Rp 圆盘上总法向力 = normal_force_N (单位: N/mm^2)
% int_0^{Rp} p(r) * 2*pi*r dr = 2*pi*Rp^2 * int_0^1 p(u)*u du = normal_force_N
area_int = 2.0 * pi * (Rp^2) * trapz(rho_norm_lut, p_lut_raw .* rho_norm_lut);
assert(area_int > 0, '压强分布积分必须大于 0');
p_lut = reshape(p_lut_raw * (normal_force_N / area_int), [], 1); % 列向量，单位: N/mm^2 (MPa)
inv_dr_lut = (n_lut - 1) / Rp;

%% ========================== 4. 构建仿真空间网格与时间轴 ==========================
r_max_bound = Rp + e + delta;
half_span = ceil((r_max_bound + 0.8) / grid_step_mm) * grid_step_mm;
x_vec = -half_span:grid_step_mm:half_span;
y_vec = x_vec;
nx = numel(x_vec);
ny = numel(y_vec);
[Xg, Yg] = meshgrid(x_vec, y_vec);

% 自适应时间步长：保证较快一轴每转至少 steps_per_fast_rev 步，且步长 <= 0.01 s
max_rpm = max([abs(rev_rpm), abs(n_abs_steady), 60.0]);
dt_raw = 60.0 / (max_rpm * steps_per_fast_rev);
dt = min(0.01, dt_raw);

% 调整 dt 使 T_max 恰好整数步，并计算每个驻留时间对应的采样步索引
n_steps = max(1, round(T_max / dt));
dt = T_max / n_steps;
t_vec = ((0:(n_steps - 1)) + 0.5) * dt; % 中点积分提高时间精度

snap_steps = round(dwell_times_s / dt);
snap_steps = max(1, min(n_steps, snap_steps));

% 计算每个时间步的公转角 th1(t) 与抛光垫绝对自转角 thp(t)
w1 = rev_rpm * (2.0 * pi / 60.0);
th1_vec = w1 * t_vec;

if enable_stepper_ramp && abs(rot_rpm) > 0
    rot_rpm_t = zeros(size(t_vec));
    active = t_vec >= ramp_enable_delay_s;
    step_k = floor((t_vec(active) - ramp_enable_delay_s) / ramp_interval_s);
    mag_t = min(abs(rot_rpm), ramp_start_rpm + ramp_step_rpm * step_k);
    rot_rpm_t(active) = sign(rot_rpm) * mag_t;
else
    rot_rpm_t = repmat(rot_rpm, size(t_vec));
end

if strcmpi(rot_speed_mode, 'absolute')
    n_abs_t = rot_rpm_t;
else
    n_abs_t = rev_rpm + rot_rpm_t;
end
w_abs_vec = n_abs_t * (2.0 * pi / 60.0);
thp_vec = deg2rad(pad_offset_phase_deg) + cumsum(w_abs_vec) * dt;

%% ========================== 5. 高速 Preston 局部包围盒积分 ==========================
fprintf('\n正在执行去除函数积分 (网格 %d×%d, dt=%.4f s, 共 %d 步)...\n', ny, nx, dt, n_steps);
tic_sim = tic;

Z_acc = zeros(ny, nx);
Z_snaps = cell(1, n_times);
next_snap_idx = 1;

c1_vec = cos(th1_vec); s1_vec = sin(th1_vec);
cp_vec = cos(thp_vec); sp_vec = sin(thp_vec);

x0 = x_vec(1);
y0 = y_vec(1);
inv_gs = 1.0 / grid_step_mm;
Rp2 = Rp * Rp;
has_tilt = abs(gamma_eff) > 1e-6;
inv_Rp = 1.0 / Rp;
k_dt = preston_k * dt;

for k = 1:n_steps
    xs = e * c1_vec(k);
    ys = e * s1_vec(k);
    xp = xs + delta * cp_vec(k);
    yp = ys + delta * sp_vec(k);

    % 仅在当前抛光垫包围盒内计算，减少约 65%~75% 无效网格运算
    ix1 = max(1,  floor((xp - Rp - x0) * inv_gs) + 1);
    ix2 = min(nx, ceil( (xp + Rp - x0) * inv_gs) + 1);
    iy1 = max(1,  floor((yp - Rp - y0) * inv_gs) + 1);
    iy2 = min(ny, ceil( (yp + Rp - y0) * inv_gs) + 1);

    if ix1 <= ix2 && iy1 <= iy2
        Xb = Xg(iy1:iy2, ix1:ix2);
        Yb = Yg(iy1:iy2, ix1:ix2);

        dx = Xb - xp;
        dy = Yb - yp;
        rho2 = dx .* dx + dy .* dy;
        in_pad = rho2 <= Rp2;

        if any(in_pad(:))
            rho = sqrt(rho2(in_pad));
            lut_idx = floor(rho * inv_dr_lut) + 1;
            lut_idx(lut_idx > n_lut) = n_lut;
            p_val = p_lut(lut_idx);

            if has_tilt
                xi_pad = dx(in_pad) * cp_vec(k) + dy(in_pad) * sp_vec(k);
                p_val = max(0.0, p_val .* (1.0 + gamma_eff * xi_pad * inv_Rp));
            end

            % 刚体速度场：绕自转轴中心 (xs, ys) 以绝对角速度 w_abs 旋转 + 公转牵连速度
            wa = w_abs_vec(k);
            vx = -w1 * ys - wa * (Yb(in_pad) - ys);
            vy =  w1 * xs + wa * (Xb(in_pad) - xs);
            vmag = sqrt(vx .* vx + vy .* vy);

            Zb = Z_acc(iy1:iy2, ix1:ix2);
            Zb(in_pad) = Zb(in_pad) + (k_dt * p_val .* vmag);
            Z_acc(iy1:iy2, ix1:ix2) = Zb;
        end
    end

    while next_snap_idx <= n_times && k == snap_steps(next_snap_idx)
        Z_snaps{next_snap_idx} = Z_acc;
        next_snap_idx = next_snap_idx + 1;
    end
end
fprintf('仿真完成，耗时 %.2f s。\n', toc(tic_sim));

%% ========================== 6. 方位谐波与形貌定量分析 ==========================
r_bin_w = max(0.25, 2.5 * grid_step_mm);
r_edges = 0:r_bin_w:(ceil(r_max_bound / r_bin_w) * r_bin_w + r_bin_w);
r_mid = 0.5 * (r_edges(1:end-1) + r_edges(2:end));
nr = numel(r_mid);

a0_prof   = nan(n_times, nr);
mk_amp    = nan(n_times, 6, nr);
mdom_sgn  = nan(n_times, nr);
summary_h = zeros(n_times, 6); % 在中区代表环带 [0.25, 0.55]*R_spot 上的相对谐波占比 (%)

fprintf('\n====================== 仿真去除函数定量指标汇总 ======================\n');
fprintf('  时长(s) | 峰值(nm) | 体积(e3 um^3) | 中区 m1(%%)  m2(%%)  m3(%%)  m4(%%) | 20%%等高线 m%d(mm)\n', m_dom);
for ti = 1:n_times
    Z = Z_snaps{ti};
    T = dwell_times_s(ti);
    peak_nm = max(Z(:));
    vol_e3um3 = sum(Z(:)) * (grid_step_mm^2); % nm * mm^2 = 1e-3 mm * 1e-6 * 1e6 = 1e3 um^3

    pos = max(Z, 0);
    sw = sum(pos(:));
    cx = sum(Xg(:) .* pos(:)) / sw;
    cy = sum(Yg(:) .* pos(:)) / sw;
    R = hypot(Xg - cx, Yg - cy);
    TH = atan2(Yg - cy, Xg - cx);

    % 确定主导谐波参考相位（在中区 [0.25, 0.55]*(Rp+e)）
    r_ref1 = max(0.5, 0.25 * (Rp + e));
    r_ref2 = max(r_ref1 + 1.0, 0.55 * (Rp + e));
    ref_m = (R >= r_ref1) & (R <= r_ref2);
    c_ref = mean(Z(ref_m) .* cos(m_dom * TH(ref_m)));
    s_ref = mean(Z(ref_m) .* sin(m_dom * TH(ref_m)));
    ph_ref = atan2(s_ref, c_ref);

    for ir = 1:nr
        mask = (R >= r_edges(ir)) & (R < r_edges(ir + 1));
        if nnz(mask) < 20, continue; end
        v = Z(mask); th = TH(mask);
        A = [ones(size(th)), cos(th), sin(th), cos(2*th), sin(2*th), ...
             cos(3*th), sin(3*th), cos(4*th), sin(4*th), cos(5*th), sin(5*th), cos(6*th), sin(6*th)];
        coef = A \ v;
        a0_prof(ti, ir) = coef(1);
        for m = 1:6
            mk_amp(ti, m, ir) = hypot(coef(2*m), coef(2*m + 1));
        end
        mdom_sgn(ti, ir) = coef(2*m_dom) * cos(ph_ref) + coef(2*m_dom + 1) * sin(ph_ref);
    end

    % 计算代表中区 [r_ref1, r_ref2] 的平均谐波占比 (%)
    mid_bins = (r_mid >= r_ref1) & (r_mid <= r_ref2) & ~isnan(a0_prof(ti, :)) & (a0_prof(ti, :) > 0.05 * peak_nm);
    if any(mid_bins)
        a0_mid = mean(a0_prof(ti, mid_bins));
        for m = 1:6
            summary_h(ti, m) = 100.0 * mean(squeeze(mk_amp(ti, m, mid_bins))) / max(a0_mid, 1e-9);
        end
    end

    % 计算 20% 峰值等高线的主导谐波半径调制幅值 (mm)
    thr20 = 0.20 * peak_nm;
    contour_m_mm = calcContourHarmonic(Xg - cx, Yg - cy, Z, thr20, m_dom);

    fprintf('  %6.1f  | %8.1f | %13.2f |   %6.2f  %6.2f  %6.2f  %6.2f | %10.3f\n', ...
        T, peak_nm, vol_e3um3, summary_h(ti, 1), summary_h(ti, 2), summary_h(ti, 3), summary_h(ti, 4), contour_m_mm);
end
fprintf('======================================================================\n');

%% ========================== 7. 结果可视化 ==========================
scr = get(0, 'ScreenSize');

% --- Figure 1: 各驻留时间 2D 去除函数云图与等高线 ---
n_cols1 = min(3, n_times);
n_rows1 = ceil(n_times / n_cols1);
fig1_w = min(round(scr(3) * 0.88), max(560, 440 * n_cols1));
fig1_h = min(round(scr(4) * 0.80), 430 * n_rows1 + 90);
fig1 = figure('Name', '去除函数仿真 - 2D 分布与等高线', ...
    'Position', [round((scr(3) - fig1_w)/2), max(50, round((scr(4) - fig1_h)/2)), fig1_w, fig1_h], ...
    'Color', 'w');

lim_xy = ceil(r_max_bound + 0.5);
for ti = 1:n_times
    Z = Z_snaps{ti};
    T = dwell_times_s(ti);
    ax = subplot(n_rows1, n_cols1, ti, 'Parent', fig1);
    imagesc(ax, x_vec, y_vec, Z);
    set(ax, 'YDir', 'normal');
    axis(ax, 'equal', 'tight');
    xlim(ax, [-lim_xy, lim_xy]); ylim(ax, [-lim_xy, lim_xy]);
    colormap(ax, turbo);
    cb = colorbar(ax); ylabel(cb, '去除深度 (nm)');
    hold(ax, 'on');
    lvls = [0.10, 0.20, 0.30, 0.50, 0.70] * max(Z(:));
    contour(ax, Xg, Yg, Z, lvls, 'w', 'LineWidth', 1.1);
    hold(ax, 'off');
    xlabel(ax, 'X (mm)'); ylabel(ax, 'Y (mm)');
    title(ax, sprintf('T = %.1f s | Peak = %.0f nm\n中区 m_%d = %.2f%% (m_1=%.1f%%, m_2=%.1f%%)', ...
        T, max(Z(:)), m_dom, summary_h(ti, m_dom), summary_h(ti, 1), summary_h(ti, 2)));
end
sgtitle(fig1, sprintf('小磨头去除函数 2D 仿真 | D=%.1fmm, e=%.1fmm, \\delta=%.2fmm, n_1=%+.0f rpm, n_{abs}=%+.0f rpm (%s)', ...
    pad_diameter_mm, e, delta, rev_rpm, n_abs_steady, strrep(pressure_model, '_', '\_')), ...
    'FontSize', 11, 'FontWeight', 'bold');

% --- Figure 2: 径向剖面、方位谐波与拍频衰减规律 (2×2) ---
fig2_w = min(round(scr(3) * 0.80), 1120);
fig2_h = min(round(scr(4) * 0.76), 720);
fig2 = figure('Name', '去除函数仿真 - 径向与谐波定量分析', ...
    'Position', [round((scr(3) - fig2_w)/2) + 25, max(50, round((scr(4) - fig2_h)/2) - 20), fig2_w, fig2_h], ...
    'Color', 'w');
tl2 = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, sprintf('去除函数定量分析 | 主导拍频模态 m=%d (\\Deltan=%.2f rpm, T_{beat}=%.2f s)', ...
    m_dom, dn_min, T_beat_dom), 'FontSize', 11, 'FontWeight', 'bold');

cols = lines(max(3, n_times));

% (1,1) 轴对称归一化径向去除率剖面 a0(r)/T
nexttile(tl2, 1);
hold on;
for ti = 1:n_times
    plot(r_mid, a0_prof(ti, :) / dwell_times_s(ti), 'LineWidth', 1.9, 'Color', cols(ti, :), ...
        'DisplayName', sprintf('T = %.1fs', dwell_times_s(ti)));
end
if Rp > e, xline(Rp - e, 'k:', sprintf('R_p-e=%.1f', Rp - e), 'HandleVisibility', 'off'); end
xline(e, 'b:', sprintf('e=%.1f', e), 'HandleVisibility', 'off');
xline(Rp, 'g:', sprintf('R_p=%.1f', Rp), 'HandleVisibility', 'off');
xline(Rp + e, 'r:', sprintf('R_p+e=%.1f', Rp + e), 'HandleVisibility', 'off');
hold off; grid on; legend('Location', 'northeast');
xlabel('径向距离 r (mm)'); ylabel('归一化去除率 a_0(r)/T (nm/s)');
title('轴对称径向去除率剖面');

% (1,2) 主导谐波 m_dom(r) 绝对深度分布（含反相符号）
nexttile(tl2, 2);
hold on;
for ti = 1:n_times
    plot(r_mid, mdom_sgn(ti, :), 'LineWidth', 1.9, 'Color', cols(ti, :), ...
        'DisplayName', sprintf('T = %.1fs', dwell_times_s(ti)));
end
yline(0, 'k--', 'HandleVisibility', 'off');
hold off; grid on; legend('Location', 'northeast');
xlabel('径向距离 r (mm)'); ylabel(sprintf('m_%d 谐波深度 (nm, 带符号)', m_dom));
title(sprintf('主导谐波 m_%d(r) 径向分布与反相特征', m_dom));

% (2,1) 中区各阶谐波 (m1~m4) 占比柱状对比
nexttile(tl2, 3);
b_data = summary_h(:, 1:4)'; % 4 x n_times
bar(1:4, b_data, 'grouped');
grid on;
xticks(1:4);
xticklabels({'m_1 (偏心)', 'm_2 (椭圆)', 'm_3 (三角)', 'm_4 (四方)'});
ylabel('中区平均相对幅值 m_k / a_0 (%)');
title('各驻留时间中区方位谐波畸变对比');
leg_str = arrayfun(@(t) sprintf('T = %.1fs', t), dwell_times_s, 'UniformOutput', false);
legend(leg_str, 'Location', 'northeast');

% (2,2) 理论拍频残余包络曲线 |B(T)| vs T
nexttile(tl2, 4);
T_curve = linspace(1, max(120, T_max * 1.25), 800);
if isinf(T_beat_dom)
    B_curve = ones(size(T_curve));
    B_pts = ones(size(dwell_times_s));
else
    u_c = pi * T_curve / T_beat_dom;
    B_curve = abs(sin(u_c) ./ u_c);
    u_p = pi * dwell_times_s / T_beat_dom;
    B_pts = abs(sin(u_p) ./ u_p);
end
plot(T_curve, 100 * B_curve, 'b-', 'LineWidth', 1.8, 'DisplayName', '理论残余系数 |sinc(T/T_{beat})|');
hold on;
plot(dwell_times_s, 100 * B_pts, 'ro', 'MarkerSize', 8, 'LineWidth', 1.8, ...
    'MarkerFaceColor', [1 0.35 0.35], 'DisplayName', '当前仿真驻留时长');
for ti = 1:n_times
    text(dwell_times_s(ti), 100 * B_pts(ti) + 4, sprintf('%.0fs (%.1f%%)', dwell_times_s(ti), 100 * B_pts(ti)), ...
        'HorizontalAlignment', 'center', 'FontSize', 8.5, 'Color', [0.75 0 0]);
end
hold off; grid on; ylim([0, 112]);
xlabel('驻留时间 T (s)'); ylabel('相对残余比例 (%)');
title(sprintf('主导模态 m_%d 拍频平均衰减规律 (T_{beat} = %.2f s)', m_dom, T_beat_dom));
legend('Location', 'northeast');

% --- Figure 3: 光滑 3D 去除函数形貌预览（可选） ---
fig3 = [];
if plot_3d_index >= 1 && plot_3d_index <= n_times
    Z3 = Z_snaps{plot_3d_index};
    T3 = dwell_times_s(plot_3d_index);
    fig3_w = min(round(scr(3) * 0.65), 860);
    fig3_h = min(round(scr(4) * 0.65), 580);
    fig3 = figure('Name', sprintf('去除函数仿真 - 3D 形貌 (T=%.1fs)', T3), ...
        'Position', [round((scr(3) - fig3_w)/2) + 50, max(50, round((scr(4) - fig3_h)/2) - 40), fig3_w, fig3_h], ...
        'Color', 'w');
    surf(Xg, Yg, Z3, 'EdgeColor', 'none', 'FaceColor', 'interp');
    shading interp;
    colormap(turbo);
    cb3 = colorbar; ylabel(cb3, '去除深度 (nm)');
    grid on; box on;
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('去除深度 (nm)');
    title(sprintf('去除函数 3D 形貌 (T=%.1fs | D=%.1fmm, e=%.1fmm, \\delta=%.2fmm, n_1=%+.0f, n_{abs}=%+.0f)', ...
        T3, pad_diameter_mm, e, delta, rev_rpm, n_abs_steady));
    view(-35, 38);
    axis tight;
    xlim([-lim_xy, lim_xy]); ylim([-lim_xy, lim_xy]);
    z_span = max(Z3(:));
    if z_span > 0
        daspect([1, 1, (z_span / (2 * lim_xy)) * 1.8]);
    end
end

if save_figures
    tag = sprintf('D%g_e%g_d%g_rev%g_rot%g', pad_diameter_mm, e, delta, rev_rpm, rot_rpm);
    tag = strrep(strrep(tag, '.', 'p'), '-', 'm');
    exportgraphics(fig1, fullfile(script_dir, sprintf('sim_tif_2d_%s.png', tag)), 'Resolution', 150);
    exportgraphics(fig2, fullfile(script_dir, sprintf('sim_tif_analysis_%s.png', tag)), 'Resolution', 150);
    if ~isempty(fig3) && isvalid(fig3)
        exportgraphics(fig3, fullfile(script_dir, sprintf('sim_tif_3d_%s.png', tag)), 'Resolution', 150);
    end
    fprintf('已保存仿真图像至: %s\n', script_dir);
end

%% ========================== 本地辅助函数 ==========================
function p_raw = buildRadialPressureLUT(model_name, u, script_dir)
    % u = rho / Rp in [0, 1]
    switch lower(model_name)
        case 'uniform'
            p_raw = ones(size(u));
        case 'hertzian'
            p_raw = sqrt(max(0.0, 1.0 - u.^2));
        case 'boussinesq'
            p_raw = 1.0 ./ sqrt(max(0.10, 1.0 - 0.90 * u.^2));
        case 'annular'
            % 环带/中间略软型（模拟常见 Ø10mm 聚氨酯抛光垫边缘磨损滚落 + 有效环带承载）
            p_raw = 0.25 + 0.35 * exp(-(u / 0.22).^2) + 0.95 * exp(-((u - 0.64) / 0.24).^2);
            p_raw = p_raw .* (1.0 - 0.75 * u.^6);
        case 'measured_fit'
            ref_dat = fullfile(script_dir, 'data', '20261230', 'spot_60s.dat');
            if isfile(ref_dat) && exist('loadSpotDat', 'file') == 2
                p_raw = deconvolveFromSpot60(ref_dat, u);
            else
                fprintf('[提示] 未找到 %s，pressure_model 自动回退为 ''annular''。\n', ref_dat);
                p_raw = buildRadialPressureLUT('annular', u, script_dir);
            end
        otherwise
            error('不支持的 pressure_model: %s', model_name);
    end
    p_raw = max(0.0, p_raw);
end

function p_lut = deconvolveFromSpot60(ref_dat, u_lut)
    % 从 20261230 实测 spot_60s.dat（D=10mm, e=3mm, n1=150, n_abs=-301）反演无量纲压强分布 p(rho/Rp)
    [Z60, x60, y60] = loadSpotDat(ref_dat);
    [X60, Y60] = meshgrid(x60, y60);
    pos = max(Z60, 0);
    cx = sum(X60(:) .* pos(:)) / sum(pos(:));
    cy = sum(Y60(:) .* pos(:)) / sum(pos(:));
    R60 = hypot(X60 - cx, Y60 - cy);

    r_edges = 0:0.25:8.25;
    r_mid = 0.5 * (r_edges(1:end-1) + r_edges(2:end));
    y_meas = zeros(numel(r_mid), 1);
    for ir = 1:numel(r_mid)
        m = (R60 >= r_edges(ir)) & (R60 < r_edges(ir + 1));
        if any(m(:)), y_meas(ir) = mean(Z60(m)) / 60.0; end
    end

    % 固定使用 spot_60s.dat 对应的标定工况反演抛光垫固有压强分布 p(u)，再映射到用户当前 Rp
    Rp0 = 5.0; e0 = 3.0;
    u_basis = linspace(0, 1, 21);
    rho_basis = u_basis * Rp0;
    nb = numel(u_basis);
    th1 = linspace(0, 2*pi, 361); th1(end) = [];
    w1 = 150.0 * 2 * pi / 60;
    wa = -301.0 * 2 * pi / 60;

    K = zeros(numel(r_mid), nb);
    du = rho_basis(2) - rho_basis(1);
    for ir = 1:numel(r_mid)
        r = r_mid(ir);
        rho = hypot(r - e0 * cos(th1), -e0 * sin(th1));
        vx = -w1 * e0 * sin(th1) + wa * e0 * sin(th1);
        vy =  w1 * e0 * cos(th1) + wa * (r - e0 * cos(th1));
        vmag = hypot(vx, vy);
        for ib = 1:nb
            wt = max(0, 1 - abs(rho - rho_basis(ib)) / du);
            wt(rho > Rp0) = 0;
            K(ir, ib) = mean(wt .* vmag);
        end
    end

    D2 = diff(eye(nb), 2);
    p_nodes = lsqnonneg([K; 15.0 * D2], [y_meas; zeros(nb - 2, 1)]);
    p_lut = interp1(u_basis, p_nodes, u_lut, 'pchip', 0);
    p_lut = max(0, p_lut);
end

function amp_mm = calcContourHarmonic(X, Y, Z, thr, m_order)
    % 计算指定深度等高线的外轮廓半径 r(theta) 的第 m_order 阶方位谐波幅值 (mm)
    n_bins = 72;
    in_mask = Z >= thr;
    if nnz(in_mask) < 30
        amp_mm = 0.0;
        return;
    end
    R = hypot(X(in_mask), Y(in_mask));
    ang_deg = mod(rad2deg(atan2(Y(in_mask), X(in_mask))), 360.0);
    bin_idx = min(n_bins, floor(ang_deg / (360.0 / n_bins)) + 1);
    r_max = accumarray(bin_idx, R, [n_bins, 1], @max, 0.0);
    th_bin = deg2rad(((0:(n_bins - 1))' + 0.5) * (360.0 / n_bins));
    cm = 2.0 * mean(r_max .* cos(m_order * th_bin));
    sm = 2.0 * mean(r_max .* sin(m_order * th_bin));
    amp_mm = hypot(cm, sm);
end
