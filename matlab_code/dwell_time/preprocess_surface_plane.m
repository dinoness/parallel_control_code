%% 初始面形数据预处理脚本
% 功能：
%   读取 Zygo 激光干涉仪原始面形 .dat 文件，按以下流水线生成可用于驻留时间计算的规则面形网格：
%     1. 读取原始相位数据（单位统一为方式 A：nm，假设数据中心已与工件物理中心对齐）
%     2. 镜像处理（坐标平移/旋转校正暂不加入，预留接口）
%     3. （有效口径裁剪、边缘腐蚀、去离群点暂不加入，预留接口）
%     4. 最小二乘去平面（去除 Piston 平移 + Tilt 倾斜，保留 Power 用于平面修形）
%     5. 可选高斯平滑处理（带 NaN 掩膜归一化卷积，不拉偏圆形边缘）
%     6. 按可调步长重采样到以 (0, 0) 为中心的规则物理网格
%
% 输出变量（同时可选保存为 .mat 文件）：
%   Z_surf        : ny × nx double 矩阵，处理后面形高度（单位：nm，有效区外为 NaN）
%   x_surf, y_surf: 1 × nx / 1 × ny 物理坐标向量（单位：mm，严格以 0 为中心，步长 = grid_step_mm）
%   valid_mask    : ny × nx logical 矩阵，有效区域掩膜（~isnan(Z_surf)）
%   surf_info     : 结构体，包含分辨率、镜像配置、去平面参数、平滑参数、PV/RMS 统计与源文件信息

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
interfero_dir = fullfile(script_dir, '..', 'interferometer_data');

% --- 1) 输入面形文件配置 ---
% 留空 '' 时运行后弹出文件选择框；填写时支持绝对路径或相对 default_data_dir 的文件名
default_data_dir = fullfile(interfero_dir, 'data', '20261230');
surface_file     = 'origion2.dat';

% 像素分辨率覆盖（1 mm = xx px）：留空 [] 自动读取 .dat 文件头 CameraRes，可填如 17.15 覆盖
override_px_per_mm = [];

% --- 2) 镜像处理开关（坐标平移/旋转校正暂不加入） ---
% 激光干涉仪测量结果若关于 Y 轴镜像对称（左右翻转），将 flip_x 设为 true
flip_x = true;           % true = 关于 Y 轴镜像翻转（左右翻转，X -> -X）
flip_y = false;          % true = 关于 X 轴镜像翻转（上下翻转，Y -> -Y）

% --- 3) 平滑处理开关 ---
enable_smooth   = true;  % 平滑处理开关：true = 启用高斯平滑；false = 跳过平滑
smooth_sigma_mm = 0.20;  % 高斯平滑标准差 (mm)，与原始像素步长无关（仅 enable_smooth=true 生效）

% --- 4) 重采样网格参数（可自由调整） ---
grid_step_mm  = 0.2;     % 输出网格步长 (mm)，例如 0.5 / 0.2 / 0.1
half_size_mm  = [];      % 输出网格半宽 (mm)，范围 [-half_size_mm, +half_size_mm]；
                         % 留空 [] 表示自动覆盖完整有效面形范围，也可手动指定（如 30 或 40）
interp_method = 'linear';% 重采样插值方式：'linear'（推荐，边缘无过冲）/ 'makima' / 'cubic'

% --- 5) 输出保存与绘图选项 ---
save_mat_file = true;    % 是否保存为 .mat 文件供驻留时间求解脚本加载
output_dir    = script_dir;
output_prefix = '';      % 输出文件名前缀（留空 '' 时自动使用 surface_<源文件名>）
show_plots    = true;    % 是否绘制 2×2 综合诊断图

%% ========================== 2. 读取原始面形数据 ==========================
assert(grid_step_mm > 0, 'grid_step_mm 必须 > 0');

if isempty(surface_file)
    start_dir = default_data_dir;
    if ~isfolder(start_dir), start_dir = script_dir; end
    [fn, fp] = uigetfile(fullfile(start_dir, '*.dat'), '选择初始面形 .dat 文件');
    if isequal(fn, 0)
        disp('已取消选择。');
        return;
    end
    surface_fullpath = fullfile(fp, fn);
else
    if isfile(surface_file)
        surface_fullpath = surface_file;
    else
        cand = fullfile(default_data_dir, surface_file);
        assert(isfile(cand), '找不到面形文件: %s', surface_file);
        surface_fullpath = cand;
    end
end

[~, src_name, src_ext] = fileparts(surface_fullpath);
[Z_raw, x_raw, y_raw, raw_meta] = readZygoRawSurface(surface_fullpath, override_px_per_mm);

[ny_raw, nx_raw] = size(Z_raw);
valid_raw = ~isnan(Z_raw);
raw_pv_nm  = max(Z_raw(valid_raw)) - min(Z_raw(valid_raw));
raw_rms_nm = sqrt(mean(Z_raw(valid_raw) .^ 2));
raw_mean_nm = mean(Z_raw(valid_raw));

fprintf('================== 读取初始面形数据 ==================\n');
fprintf('  源文件         : %s%s\n', src_name, src_ext);
fprintf('  有效区裁剪尺寸 : %d × %d px (%.2f × %.2f mm)\n', ...
    ny_raw, nx_raw, x_raw(end) - x_raw(1), y_raw(end) - y_raw(1));
fprintf('  空间分辨率     : %.3f px/mm (%.2f um/px) [文件头 %.3f px/mm]\n', ...
    raw_meta.px_per_mm, raw_meta.px_mm * 1e3, raw_meta.hdr_px_per_mm);
fprintf('  原始有效点数   : %d | 均值=%.2f nm | PV=%.2f nm | RMS=%.2f nm\n', ...
    nnz(valid_raw), raw_mean_nm, raw_pv_nm, raw_rms_nm);

%% ========================== 3. 镜像处理（预留坐标校正接口） ==========================
Z_work = Z_raw;
x_work = x_raw;
y_work = y_raw;

if flip_x
    Z_work = fliplr(Z_work);
    x_work = -fliplr(x_work);
end
if flip_y
    Z_work = flipud(Z_work);
    y_work = -fliplr(y_work);
end

% [预留] 后续若需加入中心偏移/旋转角度校正，可在此处对 (x_work, y_work) 施加刚体变换
% [预留] 后续若需加入边缘腐蚀、有效口径裁剪与去离群点，可在此处更新 Z_work 的 NaN 掩膜

%% ========================== 4. 最小二乘去平面（保留 Power） ==========================
[X_work, Y_work] = meshgrid(x_work, y_work);
valid_work = ~isnan(Z_work);

A_plane = [X_work(valid_work), Y_work(valid_work), ones(nnz(valid_work), 1)];
plane_coeff = A_plane \ Z_work(valid_work);  % [tilt_x (nm/mm); tilt_y (nm/mm); piston (nm)]

Z_plane_vals = A_plane * plane_coeff;
plane_pv_nm  = max(Z_plane_vals) - min(Z_plane_vals);

Z_detrend = nan(size(Z_work));
Z_detrend(valid_work) = Z_work(valid_work) - Z_plane_vals;

detrend_pv_nm  = max(Z_detrend(valid_work)) - min(Z_detrend(valid_work));
detrend_rms_nm = sqrt(mean(Z_detrend(valid_work) .^ 2));

%% ========================== 5. 平滑处理（可开关，带 NaN 掩膜归一化） ==========================
if enable_smooth && smooth_sigma_mm > 0
    sigma_px = smooth_sigma_mm / raw_meta.px_mm;
    if sigma_px >= 0.35
        Z_smooth = gaussianSmoothWithNaN(Z_detrend, sigma_px);
    else
        Z_smooth = Z_detrend;
    end
else
    Z_smooth = Z_detrend;
end

valid_smooth = ~isnan(Z_smooth);
smooth_pv_nm  = max(Z_smooth(valid_smooth)) - min(Z_smooth(valid_smooth));
smooth_rms_nm = sqrt(mean(Z_smooth(valid_smooth) .^ 2));
smooth_diff   = Z_smooth(valid_smooth) - Z_detrend(valid_smooth);
smooth_diff_rms_nm = sqrt(mean(smooth_diff .^ 2));

%% ========================== 6. 重采样到可调步长规则网格 ==========================
max_coord_x = max(abs(x_work));
max_coord_y = max(abs(y_work));
max_extent_mm = max(max_coord_x, max_coord_y);

if isempty(half_size_mm)
    raw_half = max_extent_mm;
else
    raw_half = double(half_size_mm);
end

% 将半宽向上对齐到 grid_step_mm 的整数倍，确保 (0, 0) 精确落在网格中心节点
n_half = ceil(raw_half / grid_step_mm - 1e-12);
half_size_actual = n_half * grid_step_mm;

x_surf = (-n_half : n_half) * grid_step_mm;
y_surf = x_surf;
[X_surf, Y_surf] = meshgrid(x_surf, y_surf);
n_grid = numel(x_surf);

use_method = lower(interp_method);
if strcmp(use_method, 'makima') && verLessThan('matlab', '9.7')
    use_method = 'cubic';
end

Z_surf = interp2(x_work, y_work, Z_smooth, X_surf, Y_surf, use_method, NaN);
valid_mask = ~isnan(Z_surf);

assert(any(valid_mask(:)), '重采样后无有效数据点，请检查 half_size_mm 和 grid_step_mm 设置！');

surf_min_nm  = min(Z_surf(valid_mask));
surf_max_nm  = max(Z_surf(valid_mask));
surf_pv_nm   = surf_max_nm - surf_min_nm;
surf_mean_nm = mean(Z_surf(valid_mask));
surf_rms_nm  = sqrt(mean(Z_surf(valid_mask) .^ 2));
surf_max_r_mm = max(hypot(X_surf(valid_mask), Y_surf(valid_mask)));

% 打印完整处理汇总
fprintf('\n================== 面形预处理汇总（方式 A: nm） ==================\n');
fprintf('  镜像处理       : flip_x=%d (Y轴镜像) | flip_y=%d (X轴镜像)\n', flip_x, flip_y);
fprintf('  拟合平面参数   : tilt_x=%+.4f nm/mm, tilt_y=%+.4f nm/mm, piston=%+.2f nm (平面PV=%.2f nm)\n', ...
    plane_coeff(1), plane_coeff(2), plane_coeff(3), plane_pv_nm);
fprintf('  去平面后统计   : PV=%.2f nm | RMS=%.2f nm\n', detrend_pv_nm, detrend_rms_nm);
fprintf('  平滑处理       : enable=%d (sigma=%.3f mm) | 平滑后 PV=%.2f nm, RMS=%.2f nm (平滑残差RMS=%.2f nm)\n', ...
    enable_smooth, smooth_sigma_mm, smooth_pv_nm, smooth_rms_nm, smooth_diff_rms_nm);
fprintf('  重采样网格     : %d × %d | 范围: [%.2f, %.2f] mm | 步长: %.4f mm (%s)\n', ...
    n_grid, n_grid, x_surf(1), x_surf(end), grid_step_mm, use_method);
fprintf('  最终输出面形   : 有效点=%d | 最大半径=%.2f mm | 范围=[%.2f, %.2f] nm\n', ...
    nnz(valid_mask), surf_max_r_mm, surf_min_nm, surf_max_nm);
fprintf('                   均值=%+.2f nm | PV=%.2f nm | RMS=%.2f nm\n', ...
    surf_mean_nm, surf_pv_nm, surf_rms_nm);
fprintf('==================================================================\n');

%% ========================== 7. 打包元数据与保存 .mat ==========================
surf_info = struct();
surf_info.unit                 = 'nm';
surf_info.grid_step_mm         = grid_step_mm;
surf_info.half_size_mm         = half_size_actual;
surf_info.grid_size            = [n_grid, n_grid];
surf_info.valid_count          = nnz(valid_mask);
surf_info.max_valid_radius_mm  = surf_max_r_mm;
surf_info.px_mm_raw            = raw_meta.px_mm;
surf_info.px_per_mm_raw        = raw_meta.px_per_mm;
surf_info.hdr_px_per_mm        = raw_meta.hdr_px_per_mm;
surf_info.wavelength_nm        = raw_meta.wl_nm;
surf_info.flip_x               = flip_x;
surf_info.flip_y               = flip_y;
surf_info.plane_coeff          = plane_coeff;
surf_info.plane_pv_nm          = plane_pv_nm;
surf_info.enable_smooth        = enable_smooth;
surf_info.smooth_sigma_mm      = smooth_sigma_mm;
surf_info.smooth_diff_rms_nm   = smooth_diff_rms_nm;
surf_info.interp_method        = use_method;
surf_info.raw_pv_nm            = raw_pv_nm;
surf_info.raw_rms_nm           = raw_rms_nm;
surf_info.detrend_pv_nm        = detrend_pv_nm;
surf_info.detrend_rms_nm       = detrend_rms_nm;
surf_info.final_pv_nm          = surf_pv_nm;
surf_info.final_rms_nm         = surf_rms_nm;
surf_info.final_mean_nm        = surf_mean_nm;
surf_info.source_file          = surface_fullpath;
surf_info.created_at           = datestr(now, 'yyyy-mm-dd HH:MM:SS');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        output_prefix = ['surface_', src_name];
    end
    sm_tag = '';
    if ~enable_smooth
        sm_tag = '_nosmooth';
    end
    step_str = strrep(sprintf('%.4g', grid_step_mm), '.', 'p');
    out_filename = sprintf('%s_step%smm%s.mat', output_prefix, step_str, sm_tag);
    out_filepath = fullfile(output_dir, out_filename);

    save(out_filepath, 'Z_surf', 'x_surf', 'y_surf', 'valid_mask', 'surf_info');
    fprintf('已保存预处理面形文件: %s\n', out_filepath);
end

%% ========================== 8. 综合可视化诊断 ==========================
if show_plots
    fig = figure('Name', sprintf('初始面形预处理诊断: %s%s', src_name, src_ext), ...
        'Color', 'w', 'Position', [80, 65, 1240, 760]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('初始面形预处理 [%s%s | flipX=%d, flipY=%d | 平滑=%d | 步长 %.3f mm]', ...
        src_name, src_ext, flip_x, flip_y, enable_smooth, grid_step_mm), ...
        'Interpreter', 'none', 'FontWeight', 'bold');

    % (1,1) 原始面形（镜像后、去平面前）
    nexttile(tl);
    plotMap2D(x_work, y_work, Z_work);
    title(sprintf('原始面形 (镜像后, 去平面前)\nPV=%.1f nm, RMS=%.1f nm', raw_pv_nm, raw_rms_nm));

    % (1,2) 去平面后面形
    nexttile(tl);
    plotMap2D(x_work, y_work, Z_detrend);
    title(sprintf('去平面后面形 (保留 Power)\nPV=%.1f nm, RMS=%.1f nm', detrend_pv_nm, detrend_rms_nm));

    % (2,1) 最终重采样输出面形 Z_surf
    nexttile(tl);
    plotMap2D(x_surf, y_surf, Z_surf);
    hold on;
    plot(0, 0, 'w+', 'MarkerSize', 10, 'LineWidth', 1.8);
    hold off;
    title(sprintf('最终输出面形 (%d×%d, %.3f mm)\nPV=%.1f nm, RMS=%.1f nm', ...
        n_grid, n_grid, grid_step_mm, surf_pv_nm, surf_rms_nm));

    % (2,2) 过中心 X/Y 剖面对比（去平面原始 vs 平滑重采样输出）
    nexttile(tl);
    [~, r0_raw] = min(abs(y_work));
    [~, c0_raw] = min(abs(x_work));
    mid_out = n_half + 1;

    hold on; grid on; box on;
    plot(x_work, Z_detrend(r0_raw, :), '-', 'Color', [0.7 0.7 0.7], ...
        'LineWidth', 1.2, 'DisplayName', '去平面原始 (X)');
    plot(y_work, Z_detrend(:, c0_raw), ':', 'Color', [0.5 0.7 0.9], ...
        'LineWidth', 1.2, 'DisplayName', '去平面原始 (Y)');
    plot(x_surf, Z_surf(mid_out, :), 'r-', 'LineWidth', 1.8, 'DisplayName', '最终输出 (X)');
    plot(y_surf, Z_surf(:, mid_out), 'b--', 'LineWidth', 1.8, 'DisplayName', '最终输出 (Y)');
    hold off;
    xlabel('距中心位置 (mm)'); ylabel('高度 Z (nm)');
    title(sprintf('中心剖面对比 (平滑残差 RMS=%.2f nm)', smooth_diff_rms_nm));
    legend('Location', 'best', 'FontSize', 8);
end

%% ========================== 本地辅助函数 ==========================

function [Z, x_mm, y_mm, meta] = readZygoRawSurface(filepath, override_px_per_mm)
    % 解析 Zygo MetroPro 二进制 .dat 文件（魔数 0x881B036F），不做 detrend
    fid = fopen(filepath, 'r', 'ieee-be');
    assert(fid > 0, '无法打开文件: %s', filepath);
    cleanupObj = onCleanup(@() fclose(fid));

    magic = fread(fid, 1, 'uint32');
    assert(magic == hex2dec('881B036F'), ...
        '文件 %s 不是有效的 Zygo 二进制 .dat 文件 (magic=0x%08X)', filepath, magic);

    fseek(fid, 6, 'bof');   hsize = fread(fid, 1, 'int32');
    fseek(fid, 60, 'bof');  ac_nbts = fread(fid, 1, 'int32');
    cn = fread(fid, 4, 'int16');
    fseek(fid, 164, 'bof'); flt = fread(fid, 6, 'float32');
    isf = flt(1); wl = flt(2); obl = flt(4); camres = flt(6);
    fseek(fid, 218, 'bof'); phase_res = fread(fid, 1, 'int16');
    fseek(fid, 256, 'bof'); data_sign = fread(fid, 1, 'int16');

    fseek(fid, hsize + ac_nbts, 'bof');
    phase = fread(fid, [cn(3), cn(4)], 'int32')';

    valid = (phase < 2147483640) & (phase > -2147483640);
    assert(any(valid(:)), '文件 %s 中没有有效相位数据', filepath);

    if phase_res == 0
        pr = 4096;
    elseif phase_res == 1
        pr = 32768;
    else
        pr = 131072;
    end
    sf = 1;
    if data_sign == 1, sf = -1; end

    Z_full = nan(size(phase));
    Z_full(valid) = double(phase(valid)) * sf * isf * obl * wl / pr * 1e9; % 单位：nm

    % 裁剪到有效数据外接框并转为标准笛卡尔 Y 向上方向
    [ys, xs] = find(valid);
    r1 = min(ys); r2 = max(ys);
    c1 = min(xs); c2 = max(xs);
    Z = flipud(Z_full(r1:r2, c1:c2));

    hdr_px_mm = double(camres) * 1e3;
    hdr_px_per_mm = 1 / hdr_px_mm;
    if ~isempty(override_px_per_mm) && override_px_per_mm > 0
        px_per_mm = double(override_px_per_mm);
        px_mm = 1 / px_per_mm;
    else
        px_per_mm = hdr_px_per_mm;
        px_mm = hdr_px_mm;
    end

    % 假设有效区中心即工件物理中心 (0, 0)
    [ny, nx] = size(Z);
    x_mm = ((0:(nx - 1)) - (nx - 1) / 2.0) * px_mm;
    y_mm = ((0:(ny - 1)) - (ny - 1) / 2.0) * px_mm;

    meta = struct();
    meta.px_mm         = px_mm;
    meta.px_per_mm     = px_per_mm;
    meta.hdr_px_per_mm = hdr_px_per_mm;
    meta.wl_nm         = double(wl) * 1e9;
    meta.ny_raw        = ny;
    meta.nx_raw        = nx;
end

function Z_out = gaussianSmoothWithNaN(Z_in, sigma_px)
    % 带 NaN 掩膜的归一化二维可分离高斯平滑（边界不向 0 塌陷，不依赖工具箱）
    half_k = max(1, ceil(3.5 * sigma_px));
    xk = -half_k : half_k;
    g  = exp(-0.5 * (xk / sigma_px) .^ 2);
    g  = g / sum(g);

    valid = ~isnan(Z_in);
    Z_zero = Z_in;
    Z_zero(~valid) = 0;
    W = double(valid);

    num = conv2(conv2(Z_zero, g, 'same'), g', 'same');
    den = conv2(conv2(W,      g, 'same'), g', 'same');

    Z_out = nan(size(Z_in));
    keep = valid & (den > 1e-12);
    Z_out(keep) = num(keep) ./ den(keep);
end

function plotMap2D(x_vec, y_vec, Z_mat)
    hImg = imagesc(x_vec, y_vec, Z_mat);
    set(hImg, 'AlphaData', ~isnan(Z_mat));
    set(gca, 'YDir', 'normal', 'Color', [0.94 0.94 0.94]);
    axis equal tight;
    colormap(gca, jet);
    cb = colorbar;
    ylabel(cb, '高度 Z (nm)');
    xlabel('X (mm)');
    ylabel('Y (mm)');
end
