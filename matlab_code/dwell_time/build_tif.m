%% 生成小磨头去除函数（TIF）脚本
% 功能：
%   输入同一工艺参数下、不同驻留时长的实测抛光斑 .dat 文件（surface_match_diff.m 导出的 SPOTDAT1 格式），
%   经过坐标镜像统一、各斑质心精对齐、多时长融合、单位换算（方式 A：nm/s）、可选轻度平滑与旋转对称化、
%   体积去除率守恒核对，生成可直接用于驻留时间计算的二维去除速率网格 R_tif(y, x)。
%
% 输出变量（同时可选保存为 .mat 文件）：
%   R_tif        : ny × nx double 矩阵，每秒去除速率（单位：nm/s），无 NaN、无负值、边界为 0
%   x_tif, y_tif : 1 × nx / 1 × ny 物理坐标向量（单位：mm，严格以 0 为中心，步长 = grid_step_mm）
%   tif_info     : 结构体，包含分辨率、体积去除率、峰值去除率、线性度 R²、对称度及源文件元数据

clear; clc; close all;

% ======================== 使用方法 =========================
% | 1、spot_files里面写文件列表，spot_times_s里面写对应的时长。|
% |   只要能分清抛光斑文件的含义即可，时长单位s。               |
% | 2、注意配置文件夹路径。                                   |
% ===========================================================

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
interfero_dir = fullfile(script_dir, '..', 'interferometer_data');
if isfolder(interfero_dir)
    addpath(interfero_dir);
end

% --- 1) 输入文件配置 ---
% 留空 {} 时运行后弹出多选对话框；填写时支持绝对路径或相对 default_data_dir 的文件名
default_data_dir = fullfile(interfero_dir, 'data', '20261230');
spot_files = { ...
    'spot_re150_ro362.1_30s_v2.dat', ...
    'spot_re150_ro362.1_60s_v2.dat', ...
    'spot_re150_ro362.1_75s_v2.dat', ...
    'spot_re150_ro362.1_90s_v2.dat' ...
};

% 各文件对应的驻留时长（单位：s）；留空 [] 时自动从文件名解析（如 _30s / _75.5s）
spot_times_s = [30,60,75,90];

% --- 2) 输出网格参数（可自由调整） ---
grid_step_mm = 0.05;     % 输出网格步长 (mm)，建议取控制点步长的整数分之一（如 0.05 或 0.1）
half_size_mm = [];       % 输出半宽 (mm)，范围 [-half_size_mm, +half_size_mm]；
                         % 留空 [] 表示自动按最大有效半径 + pad_mm 向上取整（如自动取 8 mm）
auto_pad_mm  = 1.0;      % 自动确定半宽时的外缘零边距余量 (mm)

% --- 3) 坐标系镜像开关（需与初始面形保持一致） ---
flip_x = false;          % true = 左右镜像（关于 Y 轴镜像翻转，X -> -X）
flip_y = false;          % true = 上下镜像（关于 X 轴镜像翻转，Y -> -Y）

% --- 4) 融合与预处理开关 ---
fusion_method     = 'ols_origin'; % 多时长融合方式：
                                  %   'ols_origin' - 过原点最小二乘回归 R = sum(t*Z)/sum(t^2)（推荐）
                                  %   'mean_rate'  - 各斑归一化速率 Z/t 后等权平均
align_centroid    = true;         % 是否按加权质心精对齐到 (0, 0)（推荐 true，比单点峰心更稳）
enable_smooth     = true;         % 是否对融合后 TIF 做轻度高斯平滑降噪
smooth_sigma_mm   = 0.08;         % 高斯平滑标准差 (mm)，与网格步长无关（仅 enable_smooth=true 生效）
enable_symmetrize = false;        % 对称化开关：true = 周向旋转对称平均；false = 保留真实二维分布
preserve_volume   = true;         % 平滑/对称化后是否按融合前总去除体积率做微幅守恒校准

% --- 5) 输出保存与绘图选项 ---
save_mat_file = true;             % 是否保存为 .mat 文件供驻留时间脚本直接加载
output_dir    = script_dir;       % .mat 输出目录
output_prefix = 'v2tif_re150_ro362.1'; % 输出文件名前缀（留空 '' 时按首个文件名自动生成）
show_plots    = true;             % 是否绘制 2×2 综合诊断图

%% ========================== 2. 读取各时长抛光斑 ==========================
assert(grid_step_mm > 0, 'grid_step_mm 必须 > 0');

if isempty(spot_files)
    start_dir = default_data_dir;
    if ~isfolder(start_dir), start_dir = script_dir; end
    [fn, fp] = uigetfile(fullfile(start_dir, '*.dat'), ...
        '选择同参数下不同时长的抛光斑 .dat 文件（可多选）', 'MultiSelect', 'on');
    if isequal(fn, 0)
        disp('已取消选择。');
        return;
    end
    if ischar(fn)
        spot_files = {fullfile(fp, fn)};
    else
        spot_files = cellfun(@(s) fullfile(fp, s), fn, 'UniformOutput', false);
    end
else
    for i = 1:numel(spot_files)
        if ~isfile(spot_files{i})
            cand = fullfile(default_data_dir, spot_files{i});
            assert(isfile(cand), '找不到抛光斑文件: %s', spot_files{i});
            spot_files{i} = cand;
        end
    end
end

n_spots = numel(spot_files);
if isempty(spot_times_s)
    spot_times_s = zeros(1, n_spots);
    for i = 1:n_spots
        [~, fname, ~] = fileparts(spot_files{i});
        spot_times_s(i) = parseTimeSecondsFromName(fname);
    end
else
    spot_times_s = double(spot_times_s(:).');
    assert(numel(spot_times_s) == n_spots, 'spot_times_s 长度必须与 spot_files 一致');
    assert(all(spot_times_s > 0), '所有驻留时长必须 > 0');
end

% 按时长升序排序，便于展示和线性度分析
[spot_times_s, sort_idx] = sort(spot_times_s);
spot_files = spot_files(sort_idx);

spots = struct('file', {}, 'name', {}, 'time_s', {}, 'Z_nm', {}, ...
               'x_mm', {}, 'y_mm', {}, 'px_mm', {}, 'cx_mm', {}, 'cy_mm', {}, ...
               'max_r_mm', {}, 'peak_nm', {}, 'vol_mm3', {}, 'meta', {});

fprintf('================== 读取抛光斑数据 (%d 组) ==================\n', n_spots);
for i = 1:n_spots
    [Z_raw, x_raw, y_raw, meta] = loadSpotDat(spot_files{i});

    % 统一换算为去除深度 nm（方式 A）
    switch lower(string(meta.unit))
        case "nm"
            Z_nm = double(Z_raw);
        case "mm"
            Z_nm = double(Z_raw) * 1e6;
        case "mm/min"
            Z_nm = double(Z_raw) * 1e6 * (spot_times_s(i) / 60.0);
        otherwise
            error('文件 %s 单位 "%s" 不支持，期望 nm/mm/mm/min', spot_files{i}, string(meta.unit));
    end

    Z_nm(isnan(Z_nm) | Z_nm < 0) = 0;

    % 坐标镜像翻转（与初始面形保持同一右手加工坐标系）
    if flip_x
        Z_nm  = fliplr(Z_nm);
        x_raw = -fliplr(x_raw);
    end
    if flip_y
        Z_nm  = flipud(Z_nm);
        y_raw = -fliplr(y_raw);
    end

    % 计算质心与有效最大半径
    [Xg, Yg] = meshgrid(x_raw, y_raw);
    sum_z = sum(Z_nm(:));
    assert(sum_z > 0, '文件 %s 去除量为 0，无法生成 TIF', spot_files{i});

    cx = sum(Z_nm(:) .* Xg(:)) / sum_z;
    cy = sum(Z_nm(:) .* Yg(:)) / sum_z;

    if align_centroid
        x_aligned = x_raw - cx;
        y_aligned = y_raw - cy;
    else
        x_aligned = x_raw;
        y_aligned = y_raw;
    end

    [Xga, Yga] = meshgrid(x_aligned, y_aligned);
    nz_mask = Z_nm > 0;
    max_r = max(hypot(Xga(nz_mask), Yga(nz_mask)));

    vol_mm3 = sum_z * 1e-6 * (meta.px_mm ^ 2);
    peak_nm = max(Z_nm(:));
    [~, fname, fext] = fileparts(spot_files{i});

    spots(i).file     = spot_files{i};
    spots(i).name     = [fname, fext];
    spots(i).time_s   = spot_times_s(i);
    spots(i).Z_nm     = Z_nm;
    spots(i).x_mm     = x_aligned;
    spots(i).y_mm     = y_aligned;
    spots(i).px_mm    = meta.px_mm;
    spots(i).cx_mm    = cx;
    spots(i).cy_mm    = cy;
    spots(i).max_r_mm = max_r;
    spots(i).peak_nm  = peak_nm;
    spots(i).vol_mm3  = vol_mm3;
    spots(i).meta     = meta;

    fprintf('  [%d] %-30s | t=%5.1fs | 峰值=%7.2f nm (%5.2f nm/s) | 体积率=%.4e mm³/min | 非零R=%.2f mm | 原质心=(%+.3f,%+.3f)mm\n', ...
        i, spots(i).name, spots(i).time_s, peak_nm, peak_nm / spots(i).time_s, ...
        vol_mm3 / (spots(i).time_s / 60), max_r, cx, cy);
end

%% ========================== 3. 构建统一输出网格并重采样 ==========================
max_nonzero_r = max([spots.max_r_mm]);
if isempty(half_size_mm)
    % 向上取整到 0.5 mm 整数倍，确保外缘留有完整零边距
    raw_half = ceil((max_nonzero_r + auto_pad_mm) * 2) / 2;
else
    raw_half = double(half_size_mm);
    if raw_half < max_nonzero_r
        warning('手动设置的 half_size_mm=%.2f mm 小于最大实测非零半径 %.2f mm，外缘将被截断！', ...
            raw_half, max_nonzero_r);
    end
end

% 调整为 grid_step_mm 的整数倍，保证 (0, 0) 精确落在网格中心节点上
n_half = ceil(raw_half / grid_step_mm - 1e-12);
half_size_actual = n_half * grid_step_mm;
x_tif = (-n_half : n_half) * grid_step_mm;
y_tif = x_tif;
[X_tif, Y_tif] = meshgrid(x_tif, y_tif);
n_grid = numel(x_tif);

% 将每个抛光斑重采样到统一网格（nm）
Z_stack_nm    = zeros(n_grid, n_grid, n_spots);
R_stack_nm_s  = zeros(n_grid, n_grid, n_spots);

interp_method = 'makima';
if verLessThan('matlab', '9.7') % R2019b 之前回退到 cubic
    interp_method = 'cubic';
end

for i = 1:n_spots
    Zi = interp2(spots(i).x_mm, spots(i).y_mm, spots(i).Z_nm, X_tif, Y_tif, interp_method, 0);
    Zi(isnan(Zi) | Zi < 0) = 0;
    Z_stack_nm(:, :, i)   = Zi;
    R_stack_nm_s(:, :, i) = Zi / spots(i).time_s;
end

%% ========================== 4. 多时长融合（nm/s） ==========================
switch lower(fusion_method)
    case 'ols_origin'
        % 逐像素过原点线性回归：min sum_i (Z_i - R * t_i)^2  =>  R = sum(t_i * Z_i) / sum(t_i^2)
        weights = reshape(spot_times_s, 1, 1, n_spots);
        R_fused = sum(Z_stack_nm .* weights, 3) / sum(spot_times_s .^ 2);
    case 'mean_rate'
        R_fused = mean(R_stack_nm_s, 3);
    otherwise
        error('不支持的 fusion_method: %s（可选 ''ols_origin'' 或 ''mean_rate''）', fusion_method);
end
R_fused(isnan(R_fused) | R_fused < 0) = 0;

% 记录融合基准体积去除率（用于后续守恒核对/校准）
vol_rate_fused_mm3_s = sum(R_fused(:)) * 1e-6 * (grid_step_mm ^ 2);

% 融合后再次精校质心到 (0, 0)
if align_centroid
    sum_r = sum(R_fused(:));
    cx_f = sum(R_fused(:) .* X_tif(:)) / sum_r;
    cy_f = sum(R_fused(:) .* Y_tif(:)) / sum_r;
    if hypot(cx_f, cy_f) > 1e-4
        R_fused = interp2(x_tif - cx_f, y_tif - cy_f, R_fused, X_tif, Y_tif, interp_method, 0);
        R_fused(isnan(R_fused) | R_fused < 0) = 0;
    end
end

% 评估原始融合 TIF 的圆周非对称度（用于诊断参考）
[asym_cv_pct, radial_r_diag, radial_mean_diag, radial_std_diag] = ...
    evaluateRotationalSymmetry(x_tif, y_tif, R_fused, max_nonzero_r);

%% ========================== 5. 轻度平滑与可选旋转对称化 ==========================
R_tif = R_fused;

% 5.1 轻度高斯平滑（不依赖工具箱，纯可分离卷积，零边界填充）
if enable_smooth && smooth_sigma_mm > 0
    sigma_px = smooth_sigma_mm / grid_step_mm;
    if sigma_px >= 0.35
        R_tif = gaussianSmooth2D(R_tif, sigma_px);
        R_tif(R_tif < 0) = 0;
    end
end

% 5.2 可选周向旋转对称化开关
if enable_symmetrize
    R_tif = symmetrizeRadial2D(x_tif, y_tif, R_tif, grid_step_mm);
end

% 强制最外一圈边界严格归零（避免微小卷积尾迹渗到边界）
R_tif(1, :)   = 0;
R_tif(end, :) = 0;
R_tif(:, 1)   = 0;
R_tif(:, end) = 0;
R_tif(isnan(R_tif) | R_tif < 0) = 0;

% 5.3 体积去除率守恒核对与可选微幅校准
vol_rate_before_cal_mm3_s = sum(R_tif(:)) * 1e-6 * (grid_step_mm ^ 2);
vol_drift_pct = (vol_rate_before_cal_mm3_s - vol_rate_fused_mm3_s) / vol_rate_fused_mm3_s * 100;

if preserve_volume && vol_rate_before_cal_mm3_s > 0
    R_tif = R_tif * (vol_rate_fused_mm3_s / vol_rate_before_cal_mm3_s);
end

vol_rate_final_mm3_s   = sum(R_tif(:)) * 1e-6 * (grid_step_mm ^ 2);
vol_rate_final_mm3_min = vol_rate_final_mm3_s * 60.0;
peak_rate_nm_s         = max(R_tif(:));
peak_rate_mm_min       = peak_rate_nm_s * 1e-6 * 60.0;

% 最终质心检查
sum_final = sum(R_tif(:));
cx_final  = sum(R_tif(:) .* X_tif(:)) / sum_final;
cy_final  = sum(R_tif(:) .* Y_tif(:)) / sum_final;

%% ========================== 6. 线性度与各斑一致性统计 ==========================
t_vec   = [spots.time_s];
vol_vec = [spots.vol_mm3];
pk_vec  = [spots.peak_nm];

if n_spots >= 2
    [vol_slope, vol_inter, r2_vol] = linearFit1D(t_vec, vol_vec);
    [pk_slope,  pk_inter,  r2_pk]  = linearFit1D(t_vec, pk_vec);
else
    vol_slope = vol_vec / t_vec; vol_inter = 0; r2_vol = NaN;
    pk_slope  = pk_vec  / t_vec; pk_inter  = 0; r2_pk  = NaN;
end

% 各单斑速率相对最终 TIF 的归一化均方根误差（NRMSE）
spot_nrmse_pct = zeros(1, n_spots);
tif_norm = norm(R_tif(:));
for i = 1:n_spots
    spot_nrmse_pct(i) = norm(R_stack_nm_s(:, :, i) - R_tif, 'fro') / tif_norm * 100;
end

% 打印完整汇总报告
fprintf('\n================== TIF 生成结果汇总（方式 A: nm/s） ==================\n');
fprintf('  输出网格尺寸   : %d × %d | 范围: [%.2f, %.2f] mm | 步长: %.4f mm\n', ...
    n_grid, n_grid, x_tif(1), x_tif(end), grid_step_mm);
fprintf('  融合方法       : %s | 质心对齐: %d | 镜像(X/Y): %d/%d\n', ...
    fusion_method, align_centroid, flip_x, flip_y);
fprintf('  平滑/对称化    : 平滑=%d (sigma=%.3f mm) | 旋转对称化=%d | 体积校准=%d\n', ...
    enable_smooth, smooth_sigma_mm, enable_symmetrize, preserve_volume);
fprintf('  峰值去除速率   : %.3f nm/s  (参考: %.6f mm/min)\n', peak_rate_nm_s, peak_rate_mm_min);
fprintf('  体积去除速率   : %.6e mm³/s  (%.6e mm³/min)\n', vol_rate_final_mm3_s, vol_rate_final_mm3_min);
fprintf('  后处理体积漂移 : %+.3f%% (校准前)\n', vol_drift_pct);
fprintf('  最终质心坐标   : (%+.4f, %+.4f) mm\n', cx_final, cy_final);
fprintf('  原始周向波动   : 平均 CV = %.2f%% (r = 1~%.1f mm)\n', asym_cv_pct, max(1, max_nonzero_r * 0.75));
if n_spots >= 2
    fprintf('  时间线性度 R²  : 体积 R² = %.5f (斜率 %.4e mm³/min) | 峰值 R² = %.5f (斜率 %.2f nm/s)\n', ...
        r2_vol, vol_slope * 60, r2_pk, pk_slope);
end
fprintf('  各斑 vs TIF误差: ');
for i = 1:n_spots
    fprintf('%.0fs=%.2f%%  ', t_vec(i), spot_nrmse_pct(i));
end
fprintf('\n=====================================================================\n');

%% ========================== 7. 打包元数据与保存 .mat ==========================
tif_info = struct();
tif_info.unit                   = 'nm/s';
tif_info.grid_step_mm           = grid_step_mm;
tif_info.half_size_mm           = half_size_actual;
tif_info.grid_size              = [n_grid, n_grid];
tif_info.peak_rate_nm_per_s     = peak_rate_nm_s;
tif_info.peak_rate_mm_per_min   = peak_rate_mm_min;
tif_info.vol_rate_mm3_per_s     = vol_rate_final_mm3_s;
tif_info.vol_rate_mm3_per_min   = vol_rate_final_mm3_min;
tif_info.max_nonzero_radius_mm  = max_nonzero_r;
tif_info.centroid_mm            = [cx_final, cy_final];
tif_info.fusion_method          = fusion_method;
tif_info.align_centroid         = align_centroid;
tif_info.flip_x                 = flip_x;
tif_info.flip_y                 = flip_y;
tif_info.enable_smooth          = enable_smooth;
tif_info.smooth_sigma_mm        = smooth_sigma_mm;
tif_info.enable_symmetrize      = enable_symmetrize;
tif_info.preserve_volume        = preserve_volume;
tif_info.raw_asymmetry_cv_pct   = asym_cv_pct;
tif_info.linearity_r2_volume    = r2_vol;
tif_info.linearity_r2_peak      = r2_pk;
tif_info.spot_nrmse_pct         = spot_nrmse_pct;
tif_info.source_files           = spot_files;
tif_info.dwell_times_s          = spot_times_s;
tif_info.created_at             = datestr(now, 'yyyy-mm-dd HH:MM:SS');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        [~, first_name, ~] = fileparts(spot_files{1});
        output_prefix = ['tif_', regexprep(first_name, '[_-]?\d+(\.\d+)?s$', '')];
    end
    sym_tag = '';
    if enable_symmetrize
        sym_tag = '_sym';
    end
    step_str = strrep(sprintf('%.4g', grid_step_mm), '.', 'p');
    out_filename = sprintf('%s_step%smm%s.mat', output_prefix, step_str, sym_tag);
    out_filepath = fullfile(output_dir, out_filename);

    save(out_filepath, 'R_tif', 'x_tif', 'y_tif', 'tif_info');
    fprintf('已保存 TIF 文件: %s\n', out_filepath);
end

%% ========================== 8. 综合可视化诊断 ==========================
if show_plots
    fig = figure('Name', '去除函数 (TIF) 生成诊断', 'Color', 'w', 'Position', [80, 70, 1240, 760]);
    tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    sym_label = '原始二维';
    if enable_symmetrize, sym_label = '旋转对称化'; end
    title(tl, sprintf('小磨头去除函数 TIF [%s | 步长 %.3f mm | 峰值 %.2f nm/s | 体积率 %.4e mm³/min]', ...
        sym_label, grid_step_mm, peak_rate_nm_s, vol_rate_final_mm3_min), 'FontWeight', 'bold');

    % (1,1) 二维去除速率云图 + 等高线
    nexttile(tl);
    imagesc(x_tif, y_tif, R_tif);
    set(gca, 'YDir', 'normal');
    axis equal tight;
    colormap(gca, jet);
    cb = colorbar;
    ylabel(cb, '去除速率 (nm/s)');
    hold on;
    contour(X_tif, Y_tif, R_tif, 6, 'k-', 'LineWidth', 0.6);
    plot(cx_final, cy_final, 'w+', 'MarkerSize', 10, 'LineWidth', 1.8);
    hold off;
    xlabel('X (mm)'); ylabel('Y (mm)');
    title(sprintf('最终 TIF 二维分布 (%d×%d)', n_grid, n_grid));

    % (1,2) 过中心 X/Y 剖面对比（各单斑 vs 最终 TIF）
    nexttile(tl);
    mid_idx = n_half + 1;
    hold on; grid on; box on;
    cols = lines(n_spots);
    for i = 1:n_spots
        plot(x_tif, R_stack_nm_s(mid_idx, :, i), '--', 'Color', cols(i, :), ...
            'LineWidth', 1.0, 'DisplayName', sprintf('%.0fs (X剖面)', t_vec(i)));
    end
    plot(x_tif, R_tif(mid_idx, :), 'k-', 'LineWidth', 2.2, 'DisplayName', '最终 TIF (X)');
    plot(y_tif, R_tif(:, mid_idx), 'r-.', 'LineWidth', 1.8, 'DisplayName', '最终 TIF (Y)');
    hold off;
    xlabel('距中心位置 (mm)'); ylabel('去除速率 (nm/s)');
    title('中心剖面一致性对比');
    legend('Location', 'northeast', 'FontSize', 8);

    % (2,1) 去除体积与峰值随时间线性度验证
    nexttile(tl);
    if n_spots >= 2
        t_line = linspace(0, max(t_vec) * 1.08, 100);
        yyaxis left;
        plot(t_vec, vol_vec * 1e3, 'bo', 'MarkerFaceColor', 'b', 'MarkerSize', 7, 'DisplayName', '实测体积');
        hold on;
        plot(t_line, (vol_slope * t_line + vol_inter) * 1e3, 'b-', 'LineWidth', 1.5, ...
            'DisplayName', sprintf('体积拟合 (R²=%.4f)', r2_vol));
        ylabel('去除体积 (\times 10^{-3} mm^3)');

        yyaxis right;
        plot(t_vec, pk_vec, 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7, 'DisplayName', '实测峰值');
        plot(t_line, pk_slope * t_line + pk_inter, 'r--', 'LineWidth', 1.5, ...
            'DisplayName', sprintf('峰值拟合 (R²=%.4f)', r2_pk));
        ylabel('峰值深度 (nm)');
        hold off;
        grid on; box on;
        xlabel('驻留时长 (s)');
        title('多时长线性度校验');
        legend('Location', 'northwest', 'FontSize', 8);
    else
        plot(radial_r_diag, radial_mean_diag, 'b-', 'LineWidth', 1.8); hold on;
        plot(radial_r_diag, radial_mean_diag + radial_std_diag, 'r--');
        plot(radial_r_diag, max(0, radial_mean_diag - radial_std_diag), 'r--');
        hold off; grid on; box on;
        xlabel('半径 r (mm)'); ylabel('去除速率 (nm/s)');
        title('径向均值 ± 周向标准差');
    end

    % (2,2) 三维形貌预览
    nexttile(tl);
    step_3d = max(1, floor(n_grid / 120));
    surf(X_tif(1:step_3d:end, 1:step_3d:end), ...
         Y_tif(1:step_3d:end, 1:step_3d:end), ...
         R_tif(1:step_3d:end, 1:step_3d:end), 'EdgeColor', 'none');
    shading interp;
    colormap(gca, jet);
    grid on; box on;
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('去除速率 (nm/s)');
    title('最终 TIF 三维形貌');
    view(-35, 35);
end

%% ========================== 本地辅助函数 ==========================

function t_s = parseTimeSecondsFromName(fname)
    % 从文件名中解析时长（秒），支持例如 *_30s、*_75.5s、*120s*
    tok = regexp(fname, '(?:^|[_\-\s+])(\d+(?:\.\d+)?)\s*s(?:$|[_\-\s+.])', 'tokens', 'ignorecase');
    if isempty(tok)
        tok = regexp(fname, '(\d+(?:\.\d+)?)s', 'tokens', 'ignorecase');
    end
    assert(~isempty(tok), ...
        '无法从文件名 "%s" 自动解析驻留时长（秒），请在 spot_times_s 中手动指定。', fname);
    % 取最后一个匹配，避免误匹配前面路径或编号
    t_s = str2double(tok{end}{1});
    assert(isfinite(t_s) && t_s > 0, '从 "%s" 解析得到的时长无效。', fname);
end

function Z_out = gaussianSmooth2D(Z_in, sigma_px)
    % 不依赖工具箱的可分离二维高斯平滑（零边界填充）
    half_k = max(1, ceil(3.5 * sigma_px));
    xk = -half_k : half_k;
    g  = exp(-0.5 * (xk / sigma_px) .^ 2);
    g  = g / sum(g);
    Z_out = conv2(conv2(Z_in, g, 'same'), g', 'same');
end

function R_sym = symmetrizeRadial2D(x_vec, y_vec, R_2d, grid_step_mm)
    % 对二维去除率做周向旋转对称平均，保证 r=0 处光滑连续
    [Xg, Yg] = meshgrid(x_vec, y_vec);
    R_mat = hypot(Xg, Yg);
    r_max = max(abs(x_vec(end)), abs(y_vec(end)));

    dr = grid_step_mm / 2.0;
    r_sample = 0 : dr : r_max;
    theta = linspace(0, 2 * pi, 181);
    theta(end) = []; % 去掉 2*pi 重复点

    rad_prof = zeros(size(r_sample));
    % r = 0 直接中心插值
    rad_prof(1) = interp2(x_vec, y_vec, R_2d, 0, 0, 'linear', 0);
    for k = 2:numel(r_sample)
        rk = r_sample(k);
        xq = rk * cos(theta);
        yq = rk * sin(theta);
        vals = interp2(x_vec, y_vec, R_2d, xq, yq, 'linear', 0);
        rad_prof(k) = mean(vals);
    end
    rad_prof(isnan(rad_prof) | rad_prof < 0) = 0;

    % 偶延拓 [-r, +r] 做 pchip 插值，确保 r=0 处斜率为 0（无尖刺）
    r_ext = [-fliplr(r_sample(2:end)), r_sample];
    p_ext = [fliplr(rad_prof(2:end)),  rad_prof];
    R_sym = interp1(r_ext, p_ext, R_mat, 'pchip', 0);
    R_sym(R_mat > r_max | isnan(R_sym) | R_sym < 0) = 0;
end

function [mean_cv_pct, r_bins, r_mean, r_std] = evaluateRotationalSymmetry(x_vec, y_vec, R_2d, max_r)
    % 评估二维 TIF 在 r = 1 mm ~ 0.75*max_r 范围内的周向相对波动 (CV%)
    r_hi = max(1.5, min(max_r * 0.75, max(abs(x_vec)) - 0.5));
    r_bins = linspace(0.5, r_hi, 12);
    theta = linspace(0, 2 * pi, 181);
    theta(end) = [];

    r_mean = zeros(size(r_bins));
    r_std  = zeros(size(r_bins));
    for k = 1:numel(r_bins)
        rk = r_bins(k);
        vals = interp2(x_vec, y_vec, R_2d, rk * cos(theta), rk * sin(theta), 'linear', 0);
        r_mean(k) = mean(vals);
        r_std(k)  = std(vals);
    end
    valid = (r_bins >= 1.0) & (r_mean > 0.05 * max(R_2d(:)));
    if any(valid)
        mean_cv_pct = mean(r_std(valid) ./ r_mean(valid)) * 100;
    else
        mean_cv_pct = 0;
    end
end

function [slope, intercept, r2] = linearFit1D(x, y)
    x = x(:); y = y(:);
    mx = mean(x); my = mean(y);
    denom = sum((x - mx) .^ 2);
    if denom <= 0
        slope = 0; intercept = my; r2 = NaN;
        return;
    end
    slope = sum((x - mx) .* (y - my)) / denom;
    intercept = my - slope * mx;
    y_hat = slope * x + intercept;
    ss_tot = sum((y - my) .^ 2);
    if ss_tot <= 0
        r2 = 1;
    else
        r2 = 1 - sum((y - y_hat) .^ 2) / ss_tot;
    end
end
