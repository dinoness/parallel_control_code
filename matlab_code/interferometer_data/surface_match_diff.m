%% 激光干涉仪两组面形数据匹配、尺度对齐、作差与抛光斑导出脚本
% 说明：
%   1. 解析 Zygo MetroPro 二进制 .dat 面形数据（相位高度 nm 与 CameraRes 空间分辨率）
%   2. 多分辨率 / 不同 1mm=xx px 尺度对齐与面形匹配：
%      - 支持手动指定真实像素标定值（true_px_per_mm / ref_px_per_mm / mov_px_per_mm），
%        纠正干涉仪软件中标定系数设置错误；
%      - 粗匹配：自动判别“真实光学变倍差异”与“仅软件标定差异”，并结合偏心特征或
%                0°~360° 全局搜索给出可靠初始位姿与缩放比；
%      - 精匹配：多尺度 7 自由度阻尼 Gauss-Newton + 鲁棒 IRLS（Huber -> Tukey 双权），
%                联合优化相似变换 (tx, ty, theta, scale) 与背景平面 (Piston + Tip + Tilt)。
%   3. 面形作差：ΔZ = Z_mov_aligned - Z_ref（负值代表材料去除深度，单位 nm）
%   4. 抛光斑选定与导出：
%      - 支持手动圈选（drawcircle）或自动定位最深抛光斑；
%      - 自动精定位斑中心、局部环带背景校平、自适应提取斑边缘并置零斑外背景、修补极小 NaN 坏点；
%      - 保留原始像素分辨率与原始去除深度（单位 nm），以高速紧凑二进制 .dat 导出，
%        配套 loadSpotDat.m 供后续驻留时间计算毫秒级读取。

clear; clc; close all;

%% ========================== 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end

% 1) 数据文件夹与待作差的两组文件（文件名留空 '' 时运行后弹窗选择）
%    20261230 示例：data_dir = fullfile(script_dir, 'data', '20261230');
%                   ref_file = 'origion_1mm=24_27px.dat';
%                   mov_file = '30s+60s+90s_1mm=17_15px.dat';
%    20261228 示例：data_dir = fullfile(script_dir, 'data', '20261228');
%                   ref_file = 'chushi.dat'; mov_file = '120s.dat';
data_dir = fullfile(script_dir, 'data', '20261230');
ref_file = 'origion2.dat';         % 基准面形（加工前，参考坐标系）
mov_file = '30s+60s+75s+90s_v2.dat';     % 待匹配面形（加工后）

% 2) 尺度对齐与真实像素分辨率配置（1 mm = xx pixels）
%    - ref_px_per_mm / mov_px_per_mm：留空 [] 表示自动读取 .dat 文件头 CameraRes；
%      若某次测量在干涉仪里填错了标定系数，可直接填写真实值覆盖（如 17.15）
%    - true_px_per_mm：最终输出物理坐标（mm）与导出抛光斑采用的真实分辨率（px/mm）。
%      留空 [] 时默认采用基准面形分辨率（若检测到仅标定差异，会提示核对）
ref_px_per_mm  = [];        % 基准面形分辨率覆盖值 (px/mm)，[] = 读文件头
mov_px_per_mm  = [];        % 待匹配面形分辨率覆盖值 (px/mm)，[] = 读文件头
true_px_per_mm = 17.15;     % 输出/导出采用的真实物理分辨率 (px/mm)，[] = 沿用基准分辨率

%    scale_mode 尺度匹配模式：
%      'auto'   - 推荐：自动判别“真实光学变倍”与“仅软件标定差异”，并启用 7-DOF 相似变换精配准
%      'header' - 严格按双方物理分辨率比缩放初值，再做 7-DOF 相似变换精配准
%      'rigid'  - 锁定像素 1:1（不缩放，仅 6-DOF 刚体 + 平面配准）
scale_mode = 'auto';

% 3) 作差预处理与保存选项
edge_erode_px = 2;          % 公共有效掩膜边界腐蚀像素数（0 表示不腐蚀，2~3 可去除边界毛刺）
save_figures  = false;      % 是否自动将结果图保存为 PNG

% 4) 抛光斑选定与原始数据 .dat 导出配置（单位：nm，保持原始像素步长）
export_spot           = true;      % 是否执行抛光斑选定与 .dat 导出
spot_select_mode      = 'manual';  % 'manual' = 单窗口连续框选多个斑并手动命名；'auto' = 自动选取最深斑
spot_center_mode      = 'peak';    % 'peak' = 平滑峰值/顶90%中心（单峰推荐）；'centroid' = 去除量加权质心
spot_pad_px           = 6;         % 导出矩阵在斑轮廓外额外保留的零边距像素数
spot_repair_nan       = true;      % 是否自动光滑修补抛光斑内部极小 NaN 测量空洞（保证导出无 NaN）
spot_export_dir       = '';        % 导出目录，留空 '' 默认保存到当前数据文件夹
spot_export_name      = '';        % 可选文件名前缀，留空 '' 时按手动输入名称生成 spot_<名称>.dat
plot_each_spot_detail = true;      % 是否为每个导出的抛光斑逐个弹出 2×2 详细复核图

%% ========================== 1. 读取数据 ==========================
if isempty(data_dir) || ~isfolder(data_dir)
    data_dir = script_dir;
end

if isempty(ref_file)
    [ref_file, ref_path] = uigetfile(fullfile(data_dir, '*.dat'), '选择基准面形文件（加工前）');
    if isequal(ref_file, 0), disp('已取消选择。'); return; end
    ref_fullpath = fullfile(ref_path, ref_file);
    data_dir = ref_path;
else
    ref_fullpath = resolveInputPath(ref_file, data_dir, script_dir);
end

if isempty(mov_file)
    [mov_file, mov_path] = uigetfile(fullfile(data_dir, '*.dat'), '选择待匹配面形文件（加工后）');
    if isequal(mov_file, 0), disp('已取消选择。'); return; end
    mov_fullpath = fullfile(mov_path, mov_file);
else
    mov_fullpath = resolveInputPath(mov_file, data_dir, script_dir);
end

fprintf('正在读取基准面形: %s ...\n', ref_fullpath);
S_ref = loadZygoDat(ref_fullpath, ref_px_per_mm);
fprintf('  尺寸: %d×%d, 文件头分辨率: %.2f px/mm (生效: %.2f px/mm, %.6f mm/px), 波长: %.1f nm, 外圆半径: %.2f px\n', ...
    size(S_ref.Z_full, 2), size(S_ref.Z_full, 1), S_ref.hdr_px_per_mm, S_ref.px_per_mm, S_ref.px_mm, S_ref.wl_nm, S_ref.r_o);

fprintf('正在读取待匹配面形: %s ...\n', mov_fullpath);
S_mov = loadZygoDat(mov_fullpath, mov_px_per_mm);
fprintf('  尺寸: %d×%d, 文件头分辨率: %.2f px/mm (生效: %.2f px/mm, %.6f mm/px), 波长: %.1f nm, 外圆半径: %.2f px\n', ...
    size(S_mov.Z_full, 2), size(S_mov.Z_full, 1), S_mov.hdr_px_per_mm, S_mov.px_per_mm, S_mov.px_mm, S_mov.wl_nm, S_mov.r_o);

%% ========================== 2. 尺度对齐、面形匹配与作差 ==========================
fprintf('\n正在执行尺度对齐与粗-精面形匹配 (scale_mode = %s)...\n', scale_mode);
t_start = tic;
res = matchAndSubtractSurfaces(S_ref, S_mov, edge_erode_px, scale_mode, true_px_per_mm);
t_cost = toc(t_start);

% 打印量化结果
fprintf('\n====================== 匹配与作差结果汇总 ======================\n');
fprintf('基准面形 (Ref)     : %s (文件头 %.2f px/mm)\n', S_ref.name, S_ref.hdr_px_per_mm);
fprintf('待匹配面形 (Mov)   : %s (文件头 %.2f px/mm)\n', S_mov.name, S_mov.hdr_px_per_mm);
fprintf('输出真实分辨率     : %.2f px/mm (%.6f mm/px)\n', res.px_per_mm, res.px_mm);
fprintf('尺度模式与判别     : %s\n', res.scale_note);
fprintf('计算耗时           : %.2f s\n', t_cost);
fprintf('相对外圆平移 (Δx)  : %+.2f px (%+.3f mm)\n', res.tx_px, res.tx_mm);
fprintf('相对外圆平移 (Δy)  : %+.2f px (%+.3f mm)\n', res.ty_px, res.ty_mm);
fprintf('面内旋转角 (Δθ)    : %+.3f deg (标准XY逆时针为正)\n', res.theta_deg);
fprintf('像素缩放因子 (s)   : %.5f (mov/ref，1.0 表示等像素尺寸)\n', res.scale_factor);
fprintf('公共有效像素数     : %d\n', res.valid_count);
fprintf('未加工背景残差 RMS : %.2f nm (检验配准精度)\n', res.bg_rms_nm);
fprintf('全图作差 PV / RMS  : %.1f nm / %.2f nm\n', res.diff_pv_nm, res.diff_rms_nm);
fprintf('全图最大去除深度   : %.1f nm @ (X=%.2f mm, Y=%.2f mm)\n', ...
    res.max_removal_nm, res.peak_x_mm, res.peak_y_mm);
fprintf('全图估算去除体积   : %.4e mm^3 (%.1f ×10^3 um^3)\n', ...
    res.removal_vol_mm3, res.removal_vol_mm3 * 1e6);
if ~isempty(res.scale_warning)
    fprintf('[注意] %s\n', res.scale_warning);
end
fprintf('================================================================\n');

%% ========================== 3. 结果可视化 (Plot) ==========================
% --- Figure 1: 面形匹配过程与作差总览 (2×3) ---
fig1 = figure('Name', sprintf('面形匹配与作差总览: %s - %s', S_mov.name, S_ref.name), ...
    'Position', calcFigPosition(1120, 640, -30, 15), 'Color', 'w');
t1 = tiledlayout(fig1, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(t1, sprintf('激光干涉仪面形匹配与作差分析 (%s vs %s | %.2f px/mm)', ...
    S_mov.name, S_ref.name, res.px_per_mm), ...
    'FontSize', 12, 'FontWeight', 'bold', 'Interpreter', 'none');

all_surf_vals = [res.Zref(~isnan(res.Zref)); res.Zmov_aligned(~isnan(res.Zmov_aligned))];
surf_clim = prctile(all_surf_vals, [1, 99]);

% (1,1) 基准面形（加工前）
nexttile(t1);
plotSurface2D(res.x_mm, res.y_mm, res.Zref, surf_clim);
title(sprintf('基准面形 (加工前): %s\nPV=%.1f nm, RMS=%.1f nm', ...
    S_ref.name, res.ref_pv_nm, res.ref_rms_nm), 'Interpreter', 'none');

% (1,2) 待匹配面形（匹配前原始位姿）
nexttile(t1);
plotSurface2D(res.x_mov_raw_mm, res.y_mov_raw_mm, res.Zmov_raw, surf_clim);
title(sprintf('待匹配面形 (匹配前): %s\n外圆已居中 (原分辨率 %.2f px/mm)', ...
    S_mov.name, S_mov.px_per_mm), 'Interpreter', 'none');

% (1,3) 待匹配面形（尺度对齐与匹配后）
nexttile(t1);
plotSurface2D(res.x_mm, res.y_mm, res.Zmov_aligned, surf_clim);
title(sprintf('待匹配面形 (对齐后)\n\\Deltax=%+.2f mm, \\Deltay=%+.2f mm, \\Delta\\theta=%+.2f°, s=%.4f', ...
    res.tx_mm, res.ty_mm, res.theta_deg, res.scale_factor));

% (2,1) 2D 作差结果（带最深点与截面线标注）
ax_diff = nexttile(t1);
diff_vals = res.Zdiff(~isnan(res.Zdiff));
diff_cmin = min(prctile(diff_vals, 0.05), -res.max_removal_nm);
diff_cmax = max(prctile(diff_vals, 99.5), 50);
plotSurface2D(res.x_mm, res.y_mm, res.Zdiff, [diff_cmin, diff_cmax]);
hold on;
xline(res.peak_x_mm, 'w--', 'LineWidth', 1.0);
yline(res.peak_y_mm, 'w--', 'LineWidth', 1.0);
plot(res.peak_x_mm, res.peak_y_mm, 'wx', 'MarkerSize', 10, 'LineWidth', 1.8);
hold off;
title(sprintf('面形作差 \\DeltaZ = 加工后 - 加工前\n最大去除=%.1f nm, 全图RMS=%.1f nm', ...
    res.max_removal_nm, res.diff_rms_nm), 'Interpreter', 'tex');

% (2,2) 背景配准残差检验
nexttile(t1);
bg_lim = max(30, ceil(5 * res.bg_rms_nm / 10) * 10);
plotSurface2D(res.x_mm, res.y_mm, res.Zdiff, [-bg_lim, bg_lim]);
title(sprintf('背景配准残差检验 (色标 \\pm%d nm)\n未加工背景 RMS = %.2f nm', ...
    bg_lim, res.bg_rms_nm));

% (2,3) 3D 作差形貌图
nexttile(t1);
ds_3d = 2;
[X3, Y3] = meshgrid(res.x_mm(1:ds_3d:end), res.y_mm(1:ds_3d:end));
Z3 = res.Zdiff(1:ds_3d:end, 1:ds_3d:end);
surf(X3, Y3, Z3, 'EdgeColor', 'none');
colormap(gca, jet);
clim([diff_cmin, diff_cmax]);
cb = colorbar;
ylabel(cb, '高度差 \DeltaZ (nm)');
xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('\DeltaZ (nm)');
title('面形作差 3D 形貌');
view(-35, 38);
grid on;
axis tight;

% --- Figure 2: 截面轮廓曲线与误差分布统计 (2×2) ---
fig2 = figure('Name', sprintf('作差截面轮廓与统计: %s - %s', S_mov.name, S_ref.name), ...
    'Position', calcFigPosition(1000, 600, 20, -10), 'Color', 'w');
t2 = tiledlayout(fig2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(t2, sprintf('面形作差截面轮廓与量化分析 (%s - %s)', S_mov.name, S_ref.name), ...
    'FontSize', 12, 'FontWeight', 'bold', 'Interpreter', 'none');

% (1,1) 过最深点 X 方向截面
nexttile(t2);
plot(res.x_mm, res.prof_x_nm, 'b-', 'LineWidth', 1.6);
hold on;
yline(0, 'k--', 'LineWidth', 0.9);
plot(res.peak_x_mm, -res.max_removal_nm, 'ro', 'MarkerSize', 7, 'LineWidth', 1.5);
hold off;
grid on;
xlabel('X (mm)'); ylabel('\DeltaZ (nm)');
title(sprintf('X 方向截面曲线 (Y = %.2f mm)', res.peak_y_mm));
legend({'X 截面 \DeltaZ', '零基准面', sprintf('最深点 (%.1f nm)', -res.max_removal_nm)}, ...
    'Location', 'best');

% (1,2) 过最深点 Y 方向截面
nexttile(t2);
plot(res.y_mm, res.prof_y_nm, 'Color', [0.0, 0.55, 0.2], 'LineWidth', 1.6);
hold on;
yline(0, 'k--', 'LineWidth', 0.9);
plot(res.peak_y_mm, -res.max_removal_nm, 'ro', 'MarkerSize', 7, 'LineWidth', 1.5);
hold off;
grid on;
xlabel('Y (mm)'); ylabel('\DeltaZ (nm)');
title(sprintf('Y 方向截面曲线 (X = %.2f mm)', res.peak_x_mm));
legend({'Y 截面 \DeltaZ', '零基准面', sprintf('最深点 (%.1f nm)', -res.max_removal_nm)}, ...
    'Location', 'best');

% (2,1) 作差高度分布直方图（对数纵轴）
nexttile(t2);
histogram(diff_vals, 120, 'FaceColor', [0.2, 0.5, 0.85], 'EdgeColor', 'none');
set(gca, 'YScale', 'log');
hold on;
xline(0, 'r--', 'LineWidth', 1.2);
hold off;
grid on;
xlabel('\DeltaZ (nm)'); ylabel('像素计数 (对数尺度)');
title(sprintf('作差值分布直方图 (背景中位数 = %.2f nm, 背景 RMS = %.2f nm)', ...
    res.bg_median_nm, res.bg_rms_nm));

% (2,2) 关键参数与统计结果面板
nexttile(t2);
axis off;
xlim([0 1]); ylim([0 1]);
rectangle('Position', [0.01, 0.02, 0.98, 0.96], 'EdgeColor', [0.75 0.75 0.75], ...
    'FaceColor', [0.985 0.985 0.985], 'LineWidth', 1.0);
summary_lines = {
    '{\bf【匹配与作差统计摘要】}'
    sprintf('基准: %s | 待匹配: %s', strrep(S_ref.name, '_', '\_'), strrep(S_mov.name, '_', '\_'))
    sprintf('真实分辨率: %.2f px/mm (%.6f mm/px) | 波长: %.1f nm', res.px_per_mm, res.px_mm, S_ref.wl_nm)
    '{\bf 1. 面形相似变换配准结果 (标准 XY 坐标系)}'
    sprintf('   平移 \\Deltax = %+.2f px (%+.3f mm),  \\Deltay = %+.2f px (%+.3f mm)', ...
        res.tx_px, res.tx_mm, res.ty_px, res.ty_mm)
    sprintf('   旋转 \\Delta\\theta = %+.3f° (逆时针为正) | 像素缩放 s = %.5f', ...
        res.theta_deg, res.scale_factor)
    sprintf('   未加工背景残差 RMS = %.2f nm', res.bg_rms_nm)
    '{\bf 2. 面形作差 (\DeltaZ = 后 - 前) 指标}'
    sprintf('   公共有效像素数: %d | 全图 PV / RMS: %.1f / %.2f nm', ...
        res.valid_count, res.diff_pv_nm, res.diff_rms_nm)
    sprintf('   全图最大去除深度: %.1f nm @ (X=%.2f, Y=%.2f mm)', ...
        res.max_removal_nm, res.peak_x_mm, res.peak_y_mm)
    sprintf('   全图估算去除体积: %.4e mm^3 (%.1f \\times 10^3 \\mum^3)', ...
        res.removal_vol_mm3, res.removal_vol_mm3 * 1e6)
};
text(0.03, 0.95, summary_lines, 'Units', 'normalized', ...
    'VerticalAlignment', 'top', 'FontSize', 8.2, 'Interpreter', 'tex');

%% ========================== 4. 抛光斑选定（支持多选）与原始数据 .dat 导出 ==========================
spots = [];
spot = [];
figs_spot = gobjects(0);
spot_out_paths = {};
if export_spot
    spot_opts = struct();
    spot_opts.select_mode = spot_select_mode;
    spot_opts.center_mode = spot_center_mode;
    spot_opts.pad_px      = spot_pad_px;
    spot_opts.repair_nan  = spot_repair_nan;

    spots = extractPolishingSpots(res, spot_opts);

    if ~isempty(spots)
        n_spots = numel(spots);
        if isempty(spot_export_dir)
            out_dir = fileparts(mov_fullpath);
        else
            out_dir = spot_export_dir;
            if ~isfolder(out_dir), mkdir(out_dir); end
        end

        % 交互模式下弹窗手动输入各抛光斑名称（一次填完所有已框选的斑）
        is_headless_env = batchStartupOptionUsed || ~feature('ShowFigureWindows') || ...
                          strcmpi(get(0, 'DefaultFigureVisible'), 'off');
        spot_labels = cell(1, n_spots);
        for k = 1:n_spots
            spot_labels{k} = sprintf('spot%d', k);
        end
        if strcmpi(spots(1).select_mode_used, 'manual') && ~is_headless_env
            prompts = cell(1, n_spots);
            for k = 1:n_spots
                prompts{k} = sprintf('抛光斑 #%d  (中心 X=%.1f, Y=%.1f mm | 深 %.0f nm) 名称：', ...
                    k, spots(k).center_x_global_mm, spots(k).center_y_global_mm, spots(k).peak_depth_nm);
            end
            dlg_ans = inputdlg(prompts, '手动输入各抛光斑名称（留空使用默认名）', [1, 56], spot_labels);
            if ~isempty(dlg_ans)
                for k = 1:n_spots
                    spot_labels{k} = strtrim(dlg_ans{k});
                end
            else
                fprintf('[提示] 已跳过自定义命名，将使用默认名称导出 %d 个抛光斑。\n', n_spots);
            end
        end

        [~, n1] = fileparts(S_ref.name);
        [~, n2] = fileparts(S_mov.name);
        used_names = {};
        spot_out_paths = cell(1, n_spots);
        spot_export_names = cell(1, n_spots);

        fprintf('\n====================== 抛光斑提取与批量导出汇总 (共 %d 个) ======================\n', n_spots);
        fprintf('序号  名称          全局中心 (mm)        峰值深度(nm)  等效/包络直径(mm)  去除体积(mm^3)   尺寸(px)\n');
        fprintf('---------------------------------------------------------------------------------------------------\n');

        contour_colors = {'k', 'w', [0.0, 1.0, 1.0], [1.0, 1.0, 0.0], [0.2, 1.0, 0.3], [1.0, 0.5, 1.0]};

        for k = 1:n_spots
            sk = spots(k);
            lbl_raw = spot_labels{k};
            [fname_k, disp_lbl] = buildSafeSpotFilename(lbl_raw, k, n_spots, spot_export_name, ...
                n2, n1, sk.center_x_global_mm, sk.center_y_global_mm, out_dir, ...
                ref_fullpath, mov_fullpath, used_names);
            used_names{end + 1} = lower(fname_k); %#ok<SAGROW>
            spot_export_names{k} = fname_k;
            spot_out_paths{k} = fullfile(out_dir, fname_k);
            spots(k).label = disp_lbl;
            spots(k).export_name = fname_k;
            spots(k).export_path = spot_out_paths{k};

            meta_extra = struct( ...
                'ref_file',             S_ref.name, ...
                'mov_file',             S_mov.name, ...
                'spot_index',           k, ...
                'spot_label',           disp_lbl, ...
                'select_mode',          sk.select_mode_used, ...
                'center_mode',          spot_center_mode, ...
                'center_x_global_mm',   sk.center_x_global_mm, ...
                'center_y_global_mm',   sk.center_y_global_mm, ...
                'spot_radius_mm',       sk.equiv_radius_mm, ...
                'spot_outer_radius_mm', sk.outer_radius_mm, ...
                'local_zero_shift_nm',  sk.local_zero_nm, ...
                'local_tilt_x_nm_mm',   sk.local_tilt_x_nm_mm, ...
                'local_tilt_y_nm_mm',   sk.local_tilt_y_nm_mm, ...
                'local_bg_sigma_nm',    sk.local_sigma_nm, ...
                'edge_threshold_nm',    sk.edge_thr_nm, ...
                'edge_thr_high_nm',     sk.thr_high_nm, ...
                'repaired_nan_count',   sk.repaired_nan_count, ...
                'created_at',           char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss')));

            saveSpotDat(spot_out_paths{k}, sk.Z_nm, sk.x_mm, sk.y_mm, ...
                sk.px_mm, sk.peak_depth_nm, sk.removal_vol_mm3, meta_extra);

            fprintf('#%-3d  %-12s  (%+6.2f, %+6.2f)     %8.1f     %6.2f / %-6.2f    %.4e      %dx%d\n', ...
                k, disp_lbl, sk.center_x_global_mm, sk.center_y_global_mm, ...
                sk.peak_depth_nm, 2 * sk.equiv_radius_mm, 2 * sk.outer_radius_mm, ...
                sk.removal_vol_mm3, size(sk.Z_nm, 1), size(sk.Z_nm, 2));

            % 在 Figure 1 作差图上叠加显示该斑轮廓、中心与编号标签
            if isvalid(ax_diff)
                ccol = contour_colors{mod(k - 1, numel(contour_colors)) + 1};
                hold(ax_diff, 'on');
                if ~isempty(sk.contour_global_x_mm)
                    plot(ax_diff, sk.contour_global_x_mm, sk.contour_global_y_mm, ...
                        '-', 'Color', ccol, 'LineWidth', 1.4);
                end
                plot(ax_diff, sk.center_x_global_mm, sk.center_y_global_mm, 'wo', ...
                    'MarkerSize', 7, 'LineWidth', 1.5);
                text(ax_diff, sk.center_x_global_mm + 0.6, sk.center_y_global_mm + 0.6, ...
                    sprintf('#%d %s', k, disp_lbl), 'Color', 'w', 'FontSize', 8.5, ...
                    'FontWeight', 'bold', 'BackgroundColor', [0.1, 0.1, 0.1], ...
                    'Margin', 1, 'Interpreter', 'none');
                hold(ax_diff, 'off');
            end

            % 默认逐个弹出该抛光斑的 2×2 详细复核图（窗口位置自动错开）
            if plot_each_spot_detail
                figs_spot(end + 1) = plotExportedSpot(spots(k), fname_k, k, disp_lbl); %#ok<SAGROW>
            end
        end

        fprintf('------------------------------------------------------------------------------------------\n');
        for k = 1:n_spots
            fprintf('  [#%d %s] 已导出: %s\n', k, spots(k).label, spot_out_paths{k});
        end
        fprintf('读取示例: [Z_nm, x_mm, y_mm, meta] = loadSpotDat(''%s'');\n', spot_out_paths{1});
        fprintf('==========================================================================================\n');

        % 保持向后兼容变量名（单斑时直接可用）
        spot = spots(1);
        spot_out_path = spot_out_paths{1};
    end
end

% 可选保存图像
if save_figures
    [~, n1] = fileparts(S_ref.name);
    [~, n2] = fileparts(S_mov.name);
    out_dir_fig = fileparts(mov_fullpath);
    exportgraphics(fig1, fullfile(out_dir_fig, sprintf('diff_overview_%s_minus_%s.png', n2, n1)), 'Resolution', 150);
    exportgraphics(fig2, fullfile(out_dir_fig, sprintf('diff_profile_%s_minus_%s.png', n2, n1)), 'Resolution', 150);
    for k = 1:numel(figs_spot)
        if isvalid(figs_spot(k))
            [~, ns] = fileparts(spots(k).export_name);
            exportgraphics(figs_spot(k), fullfile(out_dir_fig, sprintf('%s_preview.png', ns)), 'Resolution', 150);
        end
    end
    fprintf('已保存图像到: %s\n', out_dir_fig);
end

%% ========================== 本地辅助函数 ==========================

function fullp = resolveInputPath(fname, data_dir, script_dir)
    if isfile(fname)
        fullp = fname;
    elseif isfile(fullfile(data_dir, fname))
        fullp = fullfile(data_dir, fname);
    elseif isfile(fullfile(script_dir, fname))
        fullp = fullfile(script_dir, fname);
    else
        error('找不到输入文件: %s（已检查 data_dir=%s 与脚本目录）', fname, data_dir);
    end
end

function S = loadZygoDat(filepath, override_px_per_mm)
    % 解析 Zygo MetroPro 二进制 .dat 文件（Big-Endian，魔数 0x881B036F）
    assert(isfile(filepath), '找不到文件: %s', filepath);
    [~, nm, ext] = fileparts(filepath);

    fid = fopen(filepath, 'r', 'ieee-be');
    assert(fid > 0, '无法打开文件: %s', filepath);
    cleanupObj = onCleanup(@() fclose(fid));

    magic = fread(fid, 1, 'uint32');
    assert(magic == hex2dec('881B036F'), ...
        '文件 %s 不是标准 Zygo 二进制 .dat 格式 (magic=0x%08X)', [nm ext], magic);

    fseek(fid, 6, 'bof');
    header_size = fread(fid, 1, 'int32');

    fseek(fid, 60, 'bof');
    ac_nbytes = fread(fid, 1, 'int32');
    cn_hdr = fread(fid, 4, 'int16'); % [orgX, orgY, width, height]
    cn_width  = cn_hdr(3);
    cn_height = cn_hdr(4);

    fseek(fid, 164, 'bof');
    flt = fread(fid, 6, 'float32');
    intf_scale_factor = flt(1);
    wavelength_m      = flt(2);
    obliquity_factor  = flt(4);
    camera_res_m      = flt(6);

    fseek(fid, 218, 'bof');
    phase_res = fread(fid, 1, 'int16');

    fseek(fid, 256, 'bof');
    data_sign = fread(fid, 1, 'int16');

    % 跳过文件头与强度矩阵，读取 int32 相位矩阵
    fseek(fid, header_size + ac_nbytes, 'bof');
    phase = fread(fid, [cn_width, cn_height], 'int32')';

    valid = (phase < 2147483640) & (phase > -2147483640);

    if phase_res == 0
        phase_div = 4096;
    elseif phase_res == 1
        phase_div = 32768;
    else
        phase_div = 131072;
    end
    sign_factor = 1;
    if data_sign == 1
        sign_factor = -1;
    end

    scale_nm = sign_factor * intf_scale_factor * obliquity_factor * wavelength_m / phase_div * 1e9;
    Z_full = nan(size(phase));
    Z_full(valid) = double(phase(valid)) * scale_nm;

    % 提取外圆轮廓与内部偏心遮罩孔洞
    filled = imfill(valid, 'holes');
    cc_out = bwconncomp(filled);
    [~, idx_out] = max(cellfun(@numel, cc_out.PixelIdxList));
    mask_out = false(size(valid));
    mask_out(cc_out.PixelIdxList{idx_out}) = true;
    [yo, xo] = find(bwperim(mask_out));
    [cx_o, cy_o, r_o] = fitCircleKasa(xo, yo);

    hole = mask_out & ~valid;
    has_hole = false;
    cx_i = nan; cy_i = nan; r_i = nan; ang_hole = nan;
    if nnz(hole) > 500
        cc_in = bwconncomp(hole);
        [max_area, idx_in] = max(cellfun(@numel, cc_in.PixelIdxList));
        if max_area > 500
            mask_in = false(size(valid));
            mask_in(cc_in.PixelIdxList{idx_in}) = true;
            [yi, xi] = find(bwperim(mask_in));
            [cx_i, cy_i, r_i] = fitCircleKasa(xi, yi);
            if hypot(cx_i - cx_o, cy_i - cy_o) > 15
                has_hole = true;
                ang_hole = atan2d(cy_i - cy_o, cx_i - cx_o);
            end
        end
    end

    hdr_px_mm = double(camera_res_m) * 1e3;
    hdr_px_per_mm = 1 / hdr_px_mm;
    if nargin >= 2 && ~isempty(override_px_per_mm) && override_px_per_mm > 0
        px_per_mm = double(override_px_per_mm);
        px_mm = 1 / px_per_mm;
    else
        px_mm = hdr_px_mm;
        px_per_mm = hdr_px_per_mm;
    end

    S.name          = [nm ext];
    S.Z_full        = Z_full;
    S.valid_full    = valid;
    S.cx_o          = cx_o;
    S.cy_o          = cy_o;
    S.r_o           = r_o;
    S.has_hole      = has_hole;
    S.cx_i          = cx_i;
    S.cy_i          = cy_i;
    S.r_i           = r_i;
    S.ang_hole      = ang_hole;
    S.hdr_px_mm     = hdr_px_mm;
    S.hdr_px_per_mm = hdr_px_per_mm;
    S.px_mm         = px_mm;
    S.px_per_mm     = px_per_mm;
    S.wl_nm         = double(wavelength_m) * 1e9;
end

function [cx, cy, r] = fitCircleKasa(x, y)
    A = [x(:), y(:), ones(numel(x), 1)];
    b = x(:).^2 + y(:).^2;
    c = A \ b;
    cx = c(1) / 2;
    cy = c(2) / 2;
    r  = sqrt(c(3) + cx^2 + cy^2);
end

function res = matchAndSubtractSurfaces(S_ref, S_mov, edge_erode_px, scale_mode, true_px_per_mm)
    % 1. 分别以各自外圆圆心为中心裁剪（支持不同像素口径大小）
    hw_ref = ceil(S_ref.r_o) + 50;
    hw_mov = ceil(S_mov.r_o) + 50;
    ref_c0 = round(S_ref.cx_o); ref_r0 = round(S_ref.cy_o);
    mov_c0 = round(S_mov.cx_o); mov_r0 = round(S_mov.cy_o);

    Zref = cropCentered(S_ref.Z_full, ref_c0, ref_r0, hw_ref);
    Zmov = cropCentered(S_mov.Z_full, mov_c0, mov_r0, hw_mov);

    coords_ref = -hw_ref:hw_ref;
    coords_mov = -hw_mov:hw_mov;
    [Xg_ref, Yg_ref] = meshgrid(coords_ref, coords_ref);
    [Xg_mov, Yg_mov] = meshgrid(coords_mov, coords_mov);

    % 预去除一阶平面倾斜
    Zref_det = removePlaneLS(Zref, Xg_ref, Yg_ref);
    Zmov_det = removePlaneLS(Zmov, Xg_mov, Yg_mov);

    % 2. 确定初始像素缩放比候选（mov_px / ref_px）
    %    物理点对齐时：x_mov_px * px_mm_mov = x_ref_px * px_mm_ref
    %    => s_hdr = x_mov_px / x_ref_px = px_mm_ref / px_mm_mov = mov_px_per_mm / ref_px_per_mm
    s_hdr  = S_ref.px_mm / S_mov.px_mm;
    s_circ = S_mov.r_o / S_ref.r_o;

    switch lower(scale_mode)
        case 'rigid'
            scale_candidates = 1.0;
            allow_scale_opt  = false;
        case 'header'
            scale_candidates = s_hdr;
            allow_scale_opt  = true;
        case 'auto'
            if abs(s_hdr - s_circ) / max(s_circ, 1e-6) > 0.05
                scale_candidates = [s_circ, s_hdr];
            else
                scale_candidates = s_hdr;
            end
            allow_scale_opt = true;
        otherwise
            error('不支持的 scale_mode: %s（可选 ''auto'' / ''header'' / ''rigid''）', scale_mode);
    end

    % 3. 粗匹配（对每个候选尺度执行偏心特征粗搜或 0°~360° 全局搜索）
    ds_coarse = 6;
    Xr_c = Xg_ref(1:ds_coarse:end, 1:ds_coarse:end);
    Yr_c = Yg_ref(1:ds_coarse:end, 1:ds_coarse:end);
    Zr_c = Zref_det(1:ds_coarse:end, 1:ds_coarse:end);

    best_loss = inf;
    best_p    = [0, 0, 0, 1.0]; % [tx, ty, theta_deg, scale]
    for sc_idx = 1:numel(scale_candidates)
        s0 = scale_candidates(sc_idx);
        if S_ref.has_hole && S_mov.has_hole
            dth0 = mod(S_ref.ang_hole - S_mov.ang_hole + 180, 360) - 180;
            ref_in = [S_ref.cx_i - ref_c0; S_ref.cy_i - ref_r0];
            mov_in = [S_mov.cx_i - mov_c0; S_mov.cy_i - mov_r0] / s0;
            R0 = [cosd(dth0), -sind(dth0); sind(dth0), cosd(dth0)];
            t0 = 0.5 * (ref_in - R0 * mov_in);
            ang_grid = dth0 + (-15:3:15);
            tx_init = t0(1);
            ty_init = t0(2);
        else
            ang_grid = -180:6:174;
            tx_init = 0;
            ty_init = 0;
        end

        for th = ang_grid
            loss = evalRobustMatchLoss([tx_init, ty_init, th, s0], ...
                Zr_c, Xr_c, Yr_c, Zmov_det, coords_mov, 40);
            if loss < best_loss
                best_loss = loss;
                best_p = [tx_init, ty_init, th, s0];
            end
        end
    end

    % 4. 精匹配：多尺度 7-DOF 相似变换 + 平面联合阻尼 Gauss-Newton IRLS
    Zmov_smooth = smoothNaN(Zmov_det, 1.5);
    [Gx_mov, Gy_mov] = gradient(Zmov_smooth);

    p = best_p;
    scales    = [4, 2, 1];
    max_iters = [22, 15, 10];
    for si = 1:numel(scales)
        ds = scales(si);
        Xr = Xg_ref(1:ds:end, 1:ds:end);
        Yr = Yg_ref(1:ds:end, 1:ds:end);
        Zr = Zref_det(1:ds:end, 1:ds:end);
        p = refineGaussNewtonIRLS(p, Zr, Xr, Yr, Zmov_det, Gx_mov, Gy_mov, ...
            coords_mov, max_iters(si), allow_scale_opt);
    end

    tx_px        = p(1);
    ty_px        = p(2);
    theta_deg    = mod(p(3) + 180, 360) - 180;
    scale_factor = p(4);

    % 5. 双三次插值重采样待匹配面形至基准网格
    c = cosd(theta_deg);
    s = sind(theta_deg);
    dx = Xg_ref - tx_px;
    dy = Yg_ref - ty_px;
    Xm = scale_factor * ( c * dx + s * dy);
    Ym = scale_factor * (-s * dx + c * dy);
    Zmov_aligned = interp2(coords_mov, coords_mov, Zmov_det, Xm, Ym, 'cubic', nan);

    valid_overlap = ~isnan(Zref_det) & ~isnan(Zmov_aligned);
    if edge_erode_px > 0
        se = strel('disk', edge_erode_px, 0);
        valid_overlap = imerode(valid_overlap, se);
    end

    % 6. 鲁棒 Tukey 双权 IRLS 拟合未加工背景平面（消除两次装夹 Piston/Tip/Tilt）
    d = Zmov_aligned(valid_overlap) - Zref_det(valid_overlap);
    A = [Xg_ref(valid_overlap), Yg_ref(valid_overlap), ones(nnz(valid_overlap), 1)];
    w = ones(size(d));
    for it = 1:12
        Aw = A .* w;
        coef = (Aw' * A) \ (Aw' * d);
        r = d - A * coef;
        if it <= 3
            ar = abs(r);
            w = ones(size(ar));
            idx = ar > 30;
            w(idx) = 30 ./ ar(idx);
        else
            s_mad = 1.4826 * median(abs(r));
            c_tuk = max(4.685 * s_mad, 20);
            u = r / c_tuk;
            w = (abs(u) < 1) .* (1 - u.^2).^2;
        end
    end

    Zmov_leveled = Zmov_aligned - (coef(1) * Xg_ref + coef(2) * Yg_ref + coef(3));
    Zdiff = nan(size(Zref_det));
    Zdiff(valid_overlap) = d - A * coef;

    % 7. 确定最终输出/导出采用的真实物理分辨率 px_mm
    scale_warning = '';
    if ~isempty(true_px_per_mm) && true_px_per_mm > 0
        out_px_per_mm = double(true_px_per_mm);
        out_px_mm = 1 / out_px_per_mm;
        scale_note = sprintf('%s (用户指定真实分辨率 %.2f px/mm，精配准像素缩放 s=%.5f)', ...
            scale_mode, out_px_per_mm, scale_factor);
    else
        out_px_per_mm = S_ref.px_per_mm;
        out_px_mm = S_ref.px_mm;
        if abs(s_hdr - scale_factor) / max(scale_factor, 1e-6) > 0.05
            scale_note = sprintf('%s (检测到仅软件标定差异: 文件头比 %.4f vs 实际像素比 %.4f)', ...
                scale_mode, s_hdr, scale_factor);
            scale_warning = sprintf(['两组文件头分辨率不同 (Ref=%.2f, Mov=%.2f px/mm)，但实际图像缩放比 s=%.4f；' ...
                '当前按 Ref 分辨率 (%.2f px/mm) 输出，建议在配置区设置 true_px_per_mm 为真实标定值！'], ...
                S_ref.px_per_mm, S_mov.px_per_mm, scale_factor, out_px_per_mm);
        else
            scale_note = sprintf('%s (文件头与图像尺度一致，精配准像素缩放 s=%.5f)', ...
                scale_mode, scale_factor);
        end
    end

    % 8. 翻转为标准直角坐标系（Y 向上为正）
    Zref_out         = flipud(Zref_det);
    Zmov_raw_out     = flipud(Zmov_det);
    Zmov_aligned_out = flipud(Zmov_leveled);
    Zdiff_out        = flipud(Zdiff);

    x_mm = coords_ref * out_px_mm;
    y_mm = coords_ref * out_px_mm;
    x_mov_raw_mm = coords_mov * S_mov.px_mm;
    y_mov_raw_mm = coords_mov * S_mov.px_mm;

    % 9. 统计量化指标与过全图最深点的 XY 截面曲线
    v_diff = ~isnan(Zdiff_out);
    r_all = Zdiff_out(v_diff);
    bg_median = median(r_all);
    s_mad = 1.4826 * median(abs(r_all - bg_median));
    bg_inlier = abs(r_all - bg_median) < max(3.5 * s_mad, 25);
    bg_rms = std(r_all(bg_inlier));

    Zdiff_sm = smoothNaN(Zdiff_out, 2.5);
    [~, lin_idx] = min(Zdiff_sm(:), [], 'omitnan');
    [peak_r, peak_c] = ind2sub(size(Zdiff_out), lin_idx);
    peak_x_mm = x_mm(peak_c);
    peak_y_mm = y_mm(peak_r);

    r_win = max(1, peak_r-2):min(size(Zdiff_out, 1), peak_r+2);
    c_win = max(1, peak_c-2):min(size(Zdiff_out, 2), peak_c+2);
    local_patch = Zdiff_out(r_win, c_win);
    max_removal_nm = -min(local_patch(:), [], 'omitnan');

    removal_depth_nm = max(0, -Zdiff_out(v_diff));
    sig_mask = removal_depth_nm > max(3 * bg_rms, 30);
    removal_vol_mm3 = sum(removal_depth_nm(sig_mask)) * 1e-6 * (out_px_mm^2);

    v_ref = ~isnan(Zref_out);
    ref_vals = Zref_out(v_ref);

    res.tx_px           = tx_px;
    res.ty_px           = -ty_px;
    res.tx_mm           = tx_px * out_px_mm;
    res.ty_mm           = -ty_px * out_px_mm;
    res.theta_deg       = -theta_deg;
    res.scale_factor    = scale_factor;
    res.scale_note      = scale_note;
    res.scale_warning   = scale_warning;
    res.px_mm           = out_px_mm;
    res.px_per_mm       = out_px_per_mm;
    res.x_mm            = x_mm;
    res.y_mm            = y_mm;
    res.x_mov_raw_mm    = x_mov_raw_mm;
    res.y_mov_raw_mm    = y_mov_raw_mm;
    res.Zref            = Zref_out;
    res.Zmov_raw        = Zmov_raw_out;
    res.Zmov_aligned    = Zmov_aligned_out;
    res.Zdiff           = Zdiff_out;
    res.valid_count     = nnz(v_diff);
    res.ref_pv_nm       = max(ref_vals) - min(ref_vals);
    res.ref_rms_nm      = std(ref_vals);
    res.diff_pv_nm      = max(r_all) - min(r_all);
    res.diff_rms_nm     = std(r_all);
    res.bg_median_nm    = bg_median;
    res.bg_rms_nm       = bg_rms;
    res.peak_x_mm       = peak_x_mm;
    res.peak_y_mm       = peak_y_mm;
    res.max_removal_nm  = max_removal_nm;
    res.removal_vol_mm3 = removal_vol_mm3;
    res.prof_x_nm       = Zdiff_out(peak_r, :);
    res.prof_y_nm       = Zdiff_out(:, peak_c);
end

function spots = extractPolishingSpots(res, opts)
    % 手动连续框选多个抛光斑（方案A）或自动定位最深抛光斑，批量提取返回结构体数组
    Zdiff = res.Zdiff;
    x_mm  = res.x_mm;
    y_mm  = res.y_mm;
    [H, W] = size(Zdiff);

    select_mode = lower(opts.select_mode);
    is_headless = batchStartupOptionUsed || ~feature('ShowFigureWindows') || ...
                  strcmpi(get(0, 'DefaultFigureVisible'), 'off');
    if strcmp(select_mode, 'manual') && is_headless
        fprintf('[提示] 当前为无界面/批处理模式，spot_select_mode 自动切换为 ''auto''。\n');
        select_mode = 'auto';
    end

    if strcmp(select_mode, 'manual')
        roi_list = selectSpotCirclesInteractive(res);
        if isempty(roi_list)
            fprintf('已取消抛光斑选取。\n');
            spots = [];
            return;
        end
    else
        % 自动模式：围绕最深去除点自动估算包含背景环带的圆框
        Zsm = smoothNaN(Zdiff, 2.5);
        [~, idx_min] = min(Zsm(:), [], 'omitnan');
        [pr, pc] = ind2sub([H, W], idx_min);
        roi_cx_mm = x_mm(pc);
        roi_cy_mm = y_mm(pr);

        rough_thr = max(3.5 * res.bg_rms_nm, 30);
        rough_bw = (-Zsm > rough_thr) & ~isnan(Zsm);
        rough_bw = imfill(rough_bw, 'holes');
        L = bwlabel(rough_bw);
        lbl = L(pr, pc);
        if lbl > 0
            [ry, rx] = find(L == lbl);
            r_est_mm = max(hypot(x_mm(rx) - roi_cx_mm, y_mm(ry) - roi_cy_mm));
            roi_r_mm = max(r_est_mm * 1.35, r_est_mm + 2.0);
        else
            roi_r_mm = 8.0;
        end
        roi_list = [roi_cx_mm, roi_cy_mm, roi_r_mm];
    end

    % 依次提取每个框选圆内的抛光斑
    spots_cell = {};
    for k = 1:size(roi_list, 1)
        try
            sk = extractSingleSpotFromCircle(res, roi_list(k, 1), roi_list(k, 2), ...
                roi_list(k, 3), opts, select_mode);
            spots_cell{end + 1} = sk; %#ok<AGROW>
        catch ME
            warning('抛光斑 #%d 提取失败（已跳过）: %s', k, ME.message);
        end
    end

    if isempty(spots_cell)
        spots = [];
    else
        spots = [spots_cell{:}];
    end
end

function spot = extractSingleSpotFromCircle(res, roi_cx_mm, roi_cy_mm, roi_r_mm, opts, select_mode)
    % 对单个圆框 ROI 执行局部平面校平(Piston+Tip+Tilt)、双阈值滞后边缘提取、
    % 中心精定位、空洞修补、外缘平滑羽化与原始网格裁切
    Zdiff = res.Zdiff;
    x_mm  = res.x_mm;
    y_mm  = res.y_mm;
    px_mm = res.px_mm;
    [H, W] = size(Zdiff);
    [Xmm, Ymm] = meshgrid(x_mm, y_mm);

    % 1. 构建圆选区及初步外围背景环带（优先 88%~100% 半径，降低手动框偏小压到斑缘的风险）
    dx_roi = Xmm - roi_cx_mm;
    dy_roi = Ymm - roi_cy_mm;
    dist_roi = hypot(dx_roi, dy_roi);
    in_circle = dist_roi <= roi_r_mm;
    valid_in  = in_circle & ~isnan(Zdiff);
    assert(nnz(valid_in) >= 50, '框选区域内有效像素过少。');

    ring_mask = (dist_roi >= 0.88 * roi_r_mm) & valid_in;
    if nnz(ring_mask) < 60
        ring_mask = (dist_roi >= 0.80 * roi_r_mm) & valid_in;
    end
    if nnz(ring_mask) < 30
        ring_mask = valid_in;
    end

    % 初步鲁棒局部平面拟合（Piston + Tip + Tilt）
    [plane_coef, ring_res] = fitRobustLocalPlane(dx_roi(ring_mask), dy_roi(ring_mask), Zdiff(ring_mask));
    local_sigma_nm = 1.4826 * median(abs(ring_res - median(ring_res)));
    if isnan(local_sigma_nm) || local_sigma_nm <= 0
        local_sigma_nm = res.bg_rms_nm;
    else
        local_sigma_nm = max(local_sigma_nm, 0.5);
    end

    bg_plane = plane_coef(1) * dx_roi + plane_coef(2) * dy_roi + plane_coef(3);
    R_raw = -(Zdiff - bg_plane);
    R_in_nan = R_raw;
    R_in_nan(~in_circle) = nan;
    R_sm = smoothNaN(R_in_nan, 2.0);

    [peak_sm, lin_peak] = max(R_sm(:), [], 'omitnan');
    [pk_r, pk_c] = ind2sub([H, W], lin_peak);
    assert(peak_sm > max(3 * local_sigma_nm, 20), ...
        '所选区域内未检测到显著抛光去除斑（峰值 %.1f nm）。', peak_sm);

    % 2. 基于粗提取斑核排除斑体及外扩 1.2 mm 保护带，利用剩余纯背景精修局部平面
    coarse_thr = max(3.0 * local_sigma_nm, 0.03 * peak_sm);
    bw_coarse = (R_sm > coarse_thr) & in_circle;
    bw_coarse = imfill(imclose(bw_coarse, strel('disk', 2)), 'holes');
    Lc = bwlabel(bw_coarse);
    lbl_c = Lc(pk_r, pk_c);
    if lbl_c > 0
        core_coarse = (Lc == lbl_c);
    else
        core_coarse = bw_coarse;
    end
    guard_px = max(3, round(1.2 / px_mm));
    bg_mask = valid_in & ~imdilate(core_coarse, strel('disk', guard_px));
    if nnz(bg_mask) >= 100
        [plane_coef, bg_res] = fitRobustLocalPlane(dx_roi(bg_mask), dy_roi(bg_mask), Zdiff(bg_mask));
        local_sigma_nm = 1.4826 * median(abs(bg_res - median(bg_res)));
        if isnan(local_sigma_nm) || local_sigma_nm <= 0
            local_sigma_nm = res.bg_rms_nm;
        else
            local_sigma_nm = max(local_sigma_nm, 0.5);
        end
        bg_plane = plane_coef(1) * dx_roi + plane_coef(2) * dy_roi + plane_coef(3);
        R_raw = -(Zdiff - bg_plane);
        R_in_nan = R_raw;
        R_in_nan(~in_circle) = nan;
        R_sm = smoothNaN(R_in_nan, 2.0);
        [peak_sm, lin_peak] = max(R_sm(:), [], 'omitnan');
        [pk_r, pk_c] = ind2sub([H, W], lin_peak);
    else
        bg_mask = ring_mask;
    end

    local_zero_nm       = plane_coef(3);
    local_tilt_x_nm_mm  = plane_coef(1);
    local_tilt_y_nm_mm  = plane_coef(2);

    % 估算平滑图 R_sm 在纯背景区的噪声水平（用于设定滞后低阈值，避免过度裁剪裙边）
    sm_bg_vals = R_sm(bg_mask & ~isnan(R_sm));
    if numel(sm_bg_vals) >= 30
        sm_sigma_nm = 1.4826 * median(abs(sm_bg_vals - median(sm_bg_vals)));
    else
        sm_sigma_nm = 0.5 * local_sigma_nm;
    end
    if isnan(sm_sigma_nm) || sm_sigma_nm <= 0
        sm_sigma_nm = 0.5 * local_sigma_nm;
    end
    sm_sigma_nm = max(sm_sigma_nm, 0.5);

    % 3. 高信噪比核心斑定位 + 方位中位数径向剖面定外缘半径（保证圆形光滑边界、避免低阈值噪声毛刺）
    thr_high_nm = max([3.0 * sm_sigma_nm, 2.0 * local_sigma_nm, 0.015 * peak_sm]);
    bw_seed = (R_sm > thr_high_nm) & in_circle;
    bw_seed = imclose(bw_seed, strel('disk', 2));
    bw_seed = imfill(bw_seed, 'holes');

    L = bwlabel(bw_seed);
    lbl = L(pk_r, pk_c);
    if lbl == 0
        cc = bwconncomp(bw_seed);
        assert(cc.NumObjects > 0, '未能提取到有效抛光斑核心区域。');
        [~, big_i] = max(cellfun(@numel, cc.PixelIdxList));
        seed_mask = false(H, W);
        seed_mask(cc.PixelIdxList{big_i}) = true;
    else
        seed_mask = (L == lbl);
    end

    % 对高信噪比核心斑轮廓做圆拟合，确定外缘同心几何中心，消除局部背景起伏对形状的干扰
    [py_s, px_s] = find(bwperim(seed_mask));
    if numel(px_s) >= 20
        [geom_cx_mm, geom_cy_mm, r_seed_fit] = fitCircleKasa(x_mm(px_s), y_mm(py_s));
    else
        geom_cx_mm = x_mm(pk_c);
        geom_cy_mm = y_mm(pk_r);
        r_seed_fit = sqrt(nnz(seed_mask) * (px_mm^2) / pi);
    end
    if ~isfinite(geom_cx_mm) || ~isfinite(geom_cy_mm) || ~isfinite(r_seed_fit) || ...
       hypot(geom_cx_mm - x_mm(pk_c), geom_cy_mm - y_mm(pk_r)) > 0.5 * roi_r_mm
        geom_cx_mm = mean(x_mm(px_s));
        geom_cy_mm = mean(y_mm(py_s));
        r_seed_fit = sqrt(nnz(seed_mask) * (px_mm^2) / pi);
    end

    dist_geom = hypot(Xmm - geom_cx_mm, Ymm - geom_cy_mm);
    r_seed_p98 = prctile(dist_geom(seed_mask), 98);

    % 沿环带统计方位中位数径向剖面：360° 环带统计大幅压低随机噪声与单侧背景起伏，精准定位裙边归零半径
    edge_thr_nm = max([0.35 * sm_sigma_nm, 0.001 * peak_sm, 0.8]);
    edge_thr_nm = min(edge_thr_nm, 0.25 * thr_high_nm);

    bin_w = max(0.10, 2.0 * px_mm);
    max_in_roi = roi_r_mm - hypot(geom_cx_mm - roi_cx_mm, geom_cy_mm - roi_cy_mm);
    r_max_search = min(max_in_roi, r_seed_fit + max(2.5, 0.45 * r_seed_fit));
    r_max_search = max(r_max_search, r_seed_p98);

    r_grid = (0.5 * bin_w):bin_w:r_max_search;
    prof_med = nan(size(r_grid));
    for ir = 1:numel(r_grid)
        rmask = (dist_geom >= r_grid(ir) - 0.5 * bin_w) & ...
                (dist_geom <  r_grid(ir) + 0.5 * bin_w) & valid_in;
        if nnz(rmask) >= 20
            prof_med(ir) = median(R_raw(rmask));
        end
    end
    prof_sm = movmean(prof_med, 3, 'omitnan');

    search_idx = find(r_grid >= 0.90 * r_seed_fit & ~isnan(prof_sm));
    below_rel = find(prof_sm(search_idx) <= edge_thr_nm, 1, 'first');
    if ~isempty(below_rel)
        i2 = search_idx(below_rel);
        if below_rel > 1
            i1 = search_idx(below_rel - 1);
            v1 = prof_sm(i1);
            v2 = prof_sm(i2);
            if v1 > v2
                frac = (v1 - edge_thr_nm) / (v1 - v2);
                R_edge_mm = r_grid(i1) + max(0, min(1, frac)) * (r_grid(i2) - r_grid(i1));
            else
                R_edge_mm = r_grid(i2);
            end
        else
            R_edge_mm = r_grid(i2);
        end
    else
        R_edge_mm = r_max_search;
    end
    R_edge_mm = max(R_edge_mm, r_seed_p98);

    % 以光滑圆形支集作为抛光斑外轮廓（斑内 2D 实测去除形貌保持完全原样，不做轴对称平均）
    spot_mask = (dist_geom <= R_edge_mm) & in_circle;

    % 4. 修补抛光斑内部极小 NaN 空洞（保证导出矩阵无 NaN），并在圆轮廓外做连续径向余弦平滑归零
    R_clean = R_raw;
    internal_nan = spot_mask & isnan(R_clean);
    repaired_nan_count = nnz(internal_nan);
    if opts.repair_nan && repaired_nan_count > 0
        known_mask = spot_mask & ~isnan(R_clean);
        [ky, kx] = find(known_mask);
        [qy, qx] = find(internal_nan);
        F_fill = scatteredInterpolant(kx, ky, R_clean(known_mask), 'natural', 'nearest');
        R_clean(internal_nan) = F_fill(qx, qy);
    end

    taper_mm = max(0.30, 5.0 * px_mm); % 轮廓外约 0.30 mm 连续径向余弦羽化带，消除边界阶跃
    taper_zone = (dist_geom > R_edge_mm) & (dist_geom <= R_edge_mm + taper_mm) & in_circle & ~isnan(R_clean);

    R_spot_full = zeros(H, W);
    valid_spot = spot_mask & ~isnan(R_clean);
    R_spot_full(valid_spot) = max(0, R_clean(valid_spot));
    if any(taper_zone(:))
        taper_w = 0.5 * (1.0 + cos(pi * (dist_geom(taper_zone) - R_edge_mm) / taper_mm));
        R_spot_full(taper_zone) = max(0, R_clean(taper_zone)) .* taper_w;
    end

    % 5. 精定位抛光斑中心（支持 'peak' 或 'centroid'）
    [sy, sx] = find(valid_spot);
    svals = R_spot_full(valid_spot);
    if strcmpi(opts.center_mode, 'centroid')
        wsum = sum(svals);
        xc_px = sum(sx .* svals) / wsum;
        yc_px = sum(sy .* svals) / wsum;
    else
        top_mask = spot_mask & (R_sm >= 0.90 * peak_sm) & ~isnan(R_sm);
        [ty, tx] = find(top_mask);
        tvals = R_sm(top_mask);
        if isempty(tx)
            xc_px = pk_c;
            yc_px = pk_r;
        else
            xc_px = sum(tx .* tvals) / sum(tvals);
            yc_px = sum(ty .* tvals) / sum(tvals);
        end
    end

    center_x_global_mm = x_mm(1) + (xc_px - 1) * px_mm;
    center_y_global_mm = y_mm(1) + (yc_px - 1) * px_mm;

    % 6. 以斑中心为基准对称裁切原始网格（包含羽化带，保持原始像素步长 px_mm，不重采样）
    [ey, ex] = find(valid_spot | taper_zone);
    c_idx = round(xc_px);
    r_idx = round(yc_px);
    half_w = max([abs(ex - c_idx); abs(ey - r_idx)]) + max(0, round(opts.pad_px));

    r1 = max(1, r_idx - half_w);
    r2 = min(H, r_idx + half_w);
    c1 = max(1, c_idx - half_w);
    c2 = min(W, c_idx + half_w);

    Z_export = R_spot_full(r1:r2, c1:c2);
    x_spot_mm = x_mm(c1:c2) - center_x_global_mm;
    y_spot_mm = y_mm(r1:r2) - center_y_global_mm;

    B = bwboundaries(spot_mask, 'noholes');
    if ~isempty(B)
        bpts = B{1};
        contour_global_x_mm = x_mm(bpts(:, 2));
        contour_global_y_mm = y_mm(bpts(:, 1));
    else
        contour_global_x_mm = [];
        contour_global_y_mm = [];
    end

    peak_depth_nm   = max(Z_export(:));
    removal_vol_mm3 = sum(Z_export(:)) * 1e-6 * (px_mm^2);
    equiv_radius_mm = sqrt(nnz(spot_mask) * (px_mm^2) / pi);
    if ~isempty(contour_global_x_mm)
        outer_radius_mm = prctile(hypot(contour_global_x_mm - center_x_global_mm, ...
                                        contour_global_y_mm - center_y_global_mm), 95);
    else
        outer_radius_mm = equiv_radius_mm;
    end

    spot.Z_nm                = Z_export;
    spot.x_mm                = x_spot_mm;
    spot.y_mm                = y_spot_mm;
    spot.px_mm               = px_mm;
    spot.px_per_mm           = 1 / px_mm;
    spot.center_x_global_mm  = center_x_global_mm;
    spot.center_y_global_mm  = center_y_global_mm;
    spot.peak_depth_nm       = peak_depth_nm;
    spot.removal_vol_mm3     = removal_vol_mm3;
    spot.equiv_radius_mm     = equiv_radius_mm;
    spot.outer_radius_mm     = outer_radius_mm;
    spot.local_zero_nm       = local_zero_nm;
    spot.local_tilt_x_nm_mm  = local_tilt_x_nm_mm;
    spot.local_tilt_y_nm_mm  = local_tilt_y_nm_mm;
    spot.local_sigma_nm      = local_sigma_nm;
    spot.sm_sigma_nm         = sm_sigma_nm;
    spot.edge_thr_nm         = edge_thr_nm;
    spot.thr_high_nm         = thr_high_nm;
    spot.repaired_nan_count  = repaired_nan_count;
    spot.select_mode_used    = select_mode;
    spot.contour_global_x_mm = contour_global_x_mm;
    spot.contour_global_y_mm = contour_global_y_mm;
    spot.contour_local_x_mm  = contour_global_x_mm - center_x_global_mm;
    spot.contour_local_y_mm  = contour_global_y_mm - center_y_global_mm;
    spot.roi_r_mm            = roi_r_mm;
end

function [coef, resid] = fitRobustLocalPlane(dx, dy, z)
    % 鲁棒拟合局部背景平面 z ≈ coef(1)*dx + coef(2)*dy + coef(3)（Piston + Tip + Tilt）
    dx = dx(:);
    dy = dy(:);
    z  = z(:);
    c0 = median(z);
    coef = [0; 0; c0];
    resid = z - c0;

    n = numel(z);
    if n < 30
        return;
    end
    sx = std(dx);
    sy = std(dy);
    if sx < 1e-3 || sy < 1e-3
        return;
    end

    A_norm = [dx / sx, dy / sy, ones(n, 1)];
    coef_n = [0; 0; c0];
    for it = 1:10
        r = z - A_norm * coef_n;
        med_r = median(r);
        s_mad = 1.4826 * median(abs(r - med_r));
        if it <= 3
            delta = max(1.5 * s_mad, 4.0);
            ar = abs(r);
            w = ones(n, 1);
            idx = ar > delta;
            w(idx) = delta ./ ar(idx);
        else
            c_tuk = max(4.685 * s_mad, 8.0);
            u = r / c_tuk;
            w = (abs(u) < 1) .* (1 - u.^2).^2;
            % 抛光斑边缘仅向负方向凹陷，对显著负残差额外清零防止拉偏局部背景平面
            w(r < -max(3.0 * s_mad, 6.0)) = 0;
        end

        if nnz(w > 1e-4) < 20
            break;
        end
        Aw = A_norm .* w;
        H = Aw' * A_norm;
        if rcond(H) < 1e-8
            break;
        end
        coef_new = H \ (Aw' * z);
        if max(abs(coef_new - coef_n)) < 1e-4
            coef_n = coef_new;
            break;
        end
        coef_n = coef_new;
    end

    coef = [coef_n(1) / sx; coef_n(2) / sy; coef_n(3)];
    resid = z - (coef(1) * dx + coef(2) * dy + coef(3));
end

function roi_list = selectSpotCirclesInteractive(res)
    % 单窗口连续框选多个抛光斑（方案A）：支持【+继续框选】【撤销上一个】【完成并导出】【取消】
    roi_list = [];

    Zdiff = res.Zdiff;
    diff_vals = Zdiff(~isnan(Zdiff));
    cmin = min(prctile(diff_vals, 0.05), -res.max_removal_nm);
    cmax = max(prctile(diff_vals, 99.5), 50);

    fig_sel = figure('Name', '手动框选多个抛光斑（支持连续多选）', ...
        'Position', calcFigPosition(680, 620, 0, 0), ...
        'Color', 'w', 'NumberTitle', 'off', 'MenuBar', 'none', 'ToolBar', 'figure');
    ax_sel = axes('Parent', fig_sel, 'Position', [0.10, 0.16, 0.78, 0.72]);
    plotSurface2D(res.x_mm, res.y_mm, Zdiff, [cmin, cmax]);
    h_title = title(ax_sel, { ...
        '第 1 个斑：按住鼠标左键从抛光斑中心向外拖动拉出圆框', ...
        '（请把斑外围 1~2 mm 平坦背景也圈入）'}, ...
        'FontSize', 10, 'FontWeight', 'bold');

    roi_colors = {'w', [0.0, 1.0, 1.0], [1.0, 1.0, 0.0], ...
                  [0.2, 1.0, 0.3], [1.0, 0.5, 1.0], [1.0, 0.65, 0.1]};

    state = struct('action', 'add', 'rois', gobjects(0), 'drawing', false);
    setappdata(fig_sel, 'sel_state', state);

    btn_add = uicontrol('Parent', fig_sel, 'Style', 'pushbutton', 'String', '+ 继续框选', ...
        'Units', 'normalized', 'Position', [0.05, 0.03, 0.22, 0.065], ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.16, 0.48, 0.80], 'ForegroundColor', 'w', ...
        'Enable', 'off', 'Callback', @onAdd);
    btn_undo = uicontrol('Parent', fig_sel, 'Style', 'pushbutton', 'String', '撤销上一个', ...
        'Units', 'normalized', 'Position', [0.29, 0.03, 0.20, 0.065], ...
        'FontSize', 9.5, 'Enable', 'off', 'Callback', @onUndo);
    btn_ok = uicontrol('Parent', fig_sel, 'Style', 'pushbutton', 'String', '完成并导出 (0个)', ...
        'Units', 'normalized', 'Position', [0.51, 0.03, 0.27, 0.065], ...
        'FontSize', 9.5, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.22, 0.62, 0.32], 'ForegroundColor', 'w', ...
        'Enable', 'off', 'Callback', @onConfirm);
    uicontrol('Parent', fig_sel, 'Style', 'pushbutton', 'String', '取消', ...
        'Units', 'normalized', 'Position', [0.80, 0.03, 0.15, 0.065], ...
        'FontSize', 9.5, 'Callback', @onCancel);

    set(fig_sel, 'KeyPressFcn', @onKeyPress);
    figure(fig_sel);
    drawnow;

    fprintf('\n>>> [手动多选抛光斑] 在弹出窗口按住左键拉出第 1 个圆框；可点【+ 继续框选】连续选多个，全部选完点【完成并导出】。\n');

    need_draw = true;
    while isvalid(fig_sel)
        if need_draw
            st = getappdata(fig_sel, 'sel_state');
            st.drawing = true;
            setappdata(fig_sel, 'sel_state', st);
            set([btn_add, btn_undo, btn_ok], 'Enable', 'off');

            next_idx = numel(st.rois) + 1;
            col = roi_colors{mod(next_idx - 1, numel(roi_colors)) + 1};
            set(h_title, 'String', { ...
                sprintf('正在框选第 #%d 个斑：按住左键从斑中心向外拖动拉出圆框', next_idx), ...
                '（请包含外围 1~2 mm 平坦区；按 Esc 可退出当前拉框）'});
            drawnow;

            roi = drawcircle(ax_sel, 'Color', col, 'LineWidth', 1.8, ...
                'Label', sprintf('#%d', next_idx), 'LabelVisible', 'on', 'LabelAlpha', 0.65);

            if ~isvalid(fig_sel)
                return;
            end

            st = getappdata(fig_sel, 'sel_state');
            st.drawing = false;

            if isvalid(roi) && ~isempty(roi.Center) && roi.Radius >= max(3 * res.px_mm, 0.3)
                st.rois(end + 1) = roi;
                setappdata(fig_sel, 'sel_state', st);
                need_draw = false;
            else
                if isvalid(roi), delete(roi); end
                setappdata(fig_sel, 'sel_state', st);
                if isempty(st.rois)
                    set(h_title, 'String', { ...
                        '未拉出有效圆框，请【按住左键并向外拖动】拉出完整圆框！', ...
                        '（或点击【取消】退出导出）'});
                    drawnow;
                    need_draw = true;
                    continue;
                else
                    % 已有已选圆框时，Esc 退出当前拉框回到等待状态
                    need_draw = false;
                end
            end
        end

        if ~isvalid(fig_sel), return; end
        st = getappdata(fig_sel, 'sel_state');
        % 清理被用户右键删除的无效 ROI 并重编号
        st.rois = st.rois(isvalid(st.rois));
        for k = 1:numel(st.rois)
            st.rois(k).Label = sprintf('#%d', k);
        end
        n_cur = numel(st.rois);
        st.action = 'cancel';
        setappdata(fig_sel, 'sel_state', st);

        set(btn_add, 'Enable', 'on');
        if n_cur > 0
            set([btn_undo, btn_ok], 'Enable', 'on');
            set(btn_ok, 'String', sprintf('完成并导出 (%d个)', n_cur));
            set(h_title, 'String', { ...
                sprintf('已框选 %d 个抛光斑（可拖动任意圆心/圆周微调）', n_cur), ...
                '点【+ 继续框选】(Space) 加下一个 | 点【完成并导出】(Enter) 确认'});
        else
            set([btn_undo, btn_ok], 'Enable', 'off');
            set(btn_ok, 'String', '完成并导出 (0个)');
            set(h_title, 'String', { ...
                '当前未框选抛光斑：请点击【+ 继续框选】(Space) 拉出圆框', ...
                '或点击【取消】(Esc) 退出导出'});
        end
        drawnow;

        uiwait(fig_sel);
        if ~isvalid(fig_sel)
            return;
        end

        st = getappdata(fig_sel, 'sel_state');
        switch st.action
            case 'add'
                need_draw = true;
            case 'undo'
                valid_rois = st.rois(isvalid(st.rois));
                if ~isempty(valid_rois)
                    delete(valid_rois(end));
                    valid_rois(end) = [];
                end
                st.rois = valid_rois;
                setappdata(fig_sel, 'sel_state', st);
                need_draw = isempty(st.rois);
            case 'confirm'
                valid_rois = st.rois(isvalid(st.rois));
                if ~isempty(valid_rois)
                    roi_list = zeros(numel(valid_rois), 3);
                    for k = 1:numel(valid_rois)
                        roi_list(k, 1) = valid_rois(k).Center(1);
                        roi_list(k, 2) = valid_rois(k).Center(2);
                        roi_list(k, 3) = valid_rois(k).Radius;
                    end
                    close(fig_sel);
                    return;
                else
                    need_draw = true;
                end
            otherwise
                close(fig_sel);
                return;
        end
    end

    function onAdd(~, ~)
        if ~isvalid(fig_sel), return; end
        s = getappdata(fig_sel, 'sel_state');
        if s.drawing, return; end
        s.action = 'add';
        setappdata(fig_sel, 'sel_state', s);
        uiresume(fig_sel);
    end

    function onUndo(~, ~)
        if ~isvalid(fig_sel), return; end
        s = getappdata(fig_sel, 'sel_state');
        if s.drawing, return; end
        s.action = 'undo';
        setappdata(fig_sel, 'sel_state', s);
        uiresume(fig_sel);
    end

    function onConfirm(~, ~)
        if ~isvalid(fig_sel), return; end
        s = getappdata(fig_sel, 'sel_state');
        if s.drawing, return; end
        s.action = 'confirm';
        setappdata(fig_sel, 'sel_state', s);
        uiresume(fig_sel);
    end

    function onCancel(~, ~)
        if ~isvalid(fig_sel), return; end
        s = getappdata(fig_sel, 'sel_state');
        s.action = 'cancel';
        setappdata(fig_sel, 'sel_state', s);
        if s.drawing
            % 正在 drawcircle 阻塞中时直接关闭窗口安全退出
            delete(fig_sel);
        else
            uiresume(fig_sel);
        end
    end

    function onKeyPress(~, evt)
        if ~isvalid(fig_sel), return; end
        s = getappdata(fig_sel, 'sel_state');
        if s.drawing, return; end
        switch evt.Key
            case 'space'
                onAdd();
            case 'backspace'
                if strcmp(get(btn_undo, 'Enable'), 'on')
                    onUndo();
                end
            case 'return'
                if strcmp(get(btn_ok, 'Enable'), 'on')
                    onConfirm();
                end
            case 'escape'
                onCancel();
        end
    end
end

function [fname, disp_lbl] = buildSafeSpotFilename(lbl_raw, idx, n_total, prefix_cfg, ...
        mov_base, ref_base, cx_mm, cy_mm, out_dir, ref_fullpath, mov_fullpath, used_names)
    % 清理非法文件名字符，构造安全且防覆盖原始 Zygo .dat 的导出文件名
    lbl_clean = strtrim(lbl_raw);
    if endsWith(lower(lbl_clean), '.dat')
        lbl_clean = lbl_clean(1:end-4);
    end
    lbl_clean = regexprep(lbl_clean, '[\\/:*?"<>|\s]+', '_');
    lbl_clean = regexprep(lbl_clean, '^_+|_+$', '');

    prefix_clean = strtrim(prefix_cfg);
    if endsWith(lower(prefix_clean), '.dat')
        prefix_clean = prefix_clean(1:end-4);
    end

    if ~isempty(lbl_clean)
        disp_lbl = lbl_clean;
        if ~isempty(prefix_clean)
            base_name = sprintf('%s_%s', prefix_clean, lbl_clean);
        elseif startsWith(lower(lbl_clean), 'spot')
            base_name = lbl_clean;
        else
            base_name = sprintf('spot_%s', lbl_clean);
        end
    else
        disp_lbl = sprintf('spot%d', idx);
        if ~isempty(prefix_clean)
            if n_total > 1
                base_name = sprintf('%s_%d', prefix_clean, idx);
            else
                base_name = prefix_clean;
            end
        else
            base_name = sprintf('spot%d_%s_minus_%s_X%.1f_Y%.1f', ...
                idx, mov_base, ref_base, cx_mm, cy_mm);
        end
    end

    % 避免同批次重名或误覆盖输入原始文件
    cand = [base_name '.dat'];
    cand_full = fullfile(out_dir, cand);
    suffix = 2;
    while any(strcmpi(used_names, cand)) || ...
          strcmpi(cand_full, ref_fullpath) || strcmpi(cand_full, mov_fullpath)
        cand = sprintf('%s_%d.dat', base_name, suffix);
        cand_full = fullfile(out_dir, cand);
        suffix = suffix + 1;
    end
    fname = cand;
end

function pos = calcFigPosition(w_pref, h_pref, shift_x, shift_y)
    % 按当前屏幕逻辑分辨率自适应计算窗口位置（兼容 1080p 100%/125%/150% 缩放，保证标题栏完全可拖动）
    scr = get(0, 'ScreenSize');
    scr_w = scr(3);
    scr_h = scr(4);

    top_margin    = 105; % 预留窗口标题栏 + 菜单/工具栏高度
    bottom_margin = 55;  % 预留 Windows 任务栏高度

    w = min(w_pref, max(480, round(scr_w * 0.82)));
    h = min(h_pref, max(380, scr_h - top_margin - bottom_margin));

    x = round((scr_w - w) / 2) + shift_x;
    y = round((scr_h - top_margin - bottom_margin - h) / 2) + bottom_margin + shift_y;

    x = max(20, min(x, scr_w - w - 20));
    y = max(bottom_margin, min(y, scr_h - h - top_margin));
    pos = [x, y, w, h];
end

function saveSpotDat(filepath, Z_nm, x_mm, y_mm, px_mm, peak_depth_nm, removal_vol_mm3, meta_extra)
    % 写入轻量高速二进制 .dat 文件（与 loadSpotDat.m 配套）
    [ny, nx] = size(Z_nm);
    fid = fopen(filepath, 'w', 'ieee-le');
    assert(fid > 0, '无法创建导出文件: %s', filepath);
    cleanupObj = onCleanup(@() fclose(fid));

    meta_json_bytes = unicode2native(jsonencode(meta_extra), 'UTF-8');

    fwrite(fid, uint8('SPOTDAT1'), 'uint8');     % 8B 魔数
    fwrite(fid, uint32(1), 'uint32');            % 版本号
    fwrite(fid, uint32(ny), 'uint32');           % 行数
    fwrite(fid, uint32(nx), 'uint32');           % 列数
    fwrite(fid, double(px_mm), 'float64');       % 空间步长 (mm/px)
    fwrite(fid, double(x_mm(1)), 'float64');     % X 起点 (mm, 相对斑中心)
    fwrite(fid, double(y_mm(1)), 'float64');     % Y 起点 (mm, 相对斑中心)
    fwrite(fid, double(peak_depth_nm), 'float64');
    fwrite(fid, double(removal_vol_mm3), 'float64');
    fwrite(fid, uint32(1), 'uint32');            % unit_code: 1=nm
    fwrite(fid, uint32(1), 'uint32');            % dtype_code: 1=double
    fwrite(fid, zeros(1, 64, 'uint8'), 'uint8'); % 预留字段
    fwrite(fid, uint32(numel(meta_json_bytes)), 'uint32');
    fwrite(fid, meta_json_bytes, 'uint8');
    fwrite(fid, double(Z_nm), 'float64');        % 连续列主序矩阵，零转置读取
end

function fig3 = plotExportedSpot(spot, export_name, spot_idx, spot_lbl)
    if nargin < 3 || isempty(spot_idx), spot_idx = 1; end
    if nargin < 4 || isempty(spot_lbl), spot_lbl = sprintf('spot%d', spot_idx); end
    shift_x = 35 * (spot_idx - 1);
    shift_y = -20 * (spot_idx - 1);
    fig3 = figure('Name', sprintf('导出抛光斑 #%d [%s]: %s', spot_idx, spot_lbl, export_name), ...
        'Position', calcFigPosition(960, 580, shift_x, shift_y), 'Color', 'w');
    t3 = tiledlayout(fig3, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(t3, sprintf('抛光斑 #%d [%s] 数据复核 (%.2f px/mm | 单位: nm | %d×%d px)', ...
        spot_idx, spot_lbl, spot.px_per_mm, size(spot.Z_nm, 1), size(spot.Z_nm, 2)), ...
        'FontSize', 12, 'FontWeight', 'bold', 'Interpreter', 'none');

    % (1,1) 2D 去除深度图 + 轮廓与中心
    nexttile(t3);
    imagesc(spot.x_mm, spot.y_mm, spot.Z_nm);
    set(gca, 'YDir', 'normal');
    axis image;
    colormap(gca, jet);
    cb = colorbar;
    ylabel(cb, '去除深度 (nm)');
    hold on;
    if ~isempty(spot.contour_local_x_mm)
        plot(spot.contour_local_x_mm, spot.contour_local_y_mm, 'w--', 'LineWidth', 1.1);
    end
    plot(0, 0, 'w+', 'MarkerSize', 11, 'LineWidth', 1.8);
    hold off;
    xlabel('X (mm, 相对斑中心)'); ylabel('Y (mm, 相对斑中心)');
    title(sprintf('2D 去除深度 (%d×%d px)\n峰值 = %.1f nm, 等效直径 = %.2f mm (包络 %.2f mm)', ...
        size(spot.Z_nm, 1), size(spot.Z_nm, 2), spot.peak_depth_nm, ...
        2 * spot.equiv_radius_mm, 2 * spot.outer_radius_mm));

    % (1,2) 3D 去除形貌
    nexttile(t3);
    [Xs, Ys] = meshgrid(spot.x_mm, spot.y_mm);
    surf(Xs, Ys, spot.Z_nm, 'EdgeColor', 'none');
    colormap(gca, jet);
    cb2 = colorbar;
    ylabel(cb2, '去除深度 (nm)');
    xlabel('X (mm)'); ylabel('Y (mm)'); zlabel('去除深度 (nm)');
    title(sprintf('3D 去除形貌 (去除体积 = %.4e mm^3)', spot.removal_vol_mm3));
    view(-35, 38);
    grid on;
    axis tight;

    % (2,1) 过中心 X / Y 截面对比
    nexttile(t3);
    [~, r0] = min(abs(spot.y_mm));
    [~, c0] = min(abs(spot.x_mm));
    plot(spot.x_mm, spot.Z_nm(r0, :), 'b-', 'LineWidth', 1.6);
    hold on;
    plot(spot.y_mm, spot.Z_nm(:, c0), 'r--', 'LineWidth', 1.6);
    yline(0, 'k:', 'LineWidth', 0.9);
    hold off;
    grid on;
    xlabel('相对中心坐标 (mm)'); ylabel('去除深度 (nm)');
    title('过中心 X / Y 截面去除轮廓');
    legend({'X 截面', 'Y 截面'}, 'Location', 'best');

    % (2,2) 导出信息摘要
    nexttile(t3);
    axis off;
    xlim([0 1]); ylim([0 1]);
    rectangle('Position', [0.01, 0.02, 0.98, 0.96], 'EdgeColor', [0.75 0.75 0.75], ...
        'FaceColor', [0.985 0.985 0.985], 'LineWidth', 1.0);
    disp_name = strrep(export_name, '_', '\_');
    if strlength(export_name) > 46
        mid = floor(strlength(export_name) / 2);
        disp_name_lines = { ...
            sprintf('导出文件名:  %s', strrep(extractBefore(export_name, mid + 1), '_', '\_')), ...
            sprintf('                    %s', strrep(extractAfter(export_name, mid), '_', '\_'))};
    else
        disp_name_lines = {sprintf('导出文件名:  %s', disp_name)};
    end
    info_lines = [ ...
        {'{\bf【导出抛光斑数据摘要】}'}, ...
        disp_name_lines, ...
        {sprintf('矩阵尺寸: %d \\times %d px (步长 %.6f mm/px)', ...
            size(spot.Z_nm, 1), size(spot.Z_nm, 2), spot.px_mm), ...
         sprintf('真实分辨率: %.2f px/mm | 高度单位: nm (正值=去除深度)', spot.px_per_mm), ...
         sprintf('坐标范围: X \\in [%.2f, %.2f] mm, Y \\in [%.2f, %.2f] mm', ...
            spot.x_mm(1), spot.x_mm(end), spot.y_mm(1), spot.y_mm(end)), ...
         sprintf('选定方式: %s | 局部平面校平: Z_0=%+.2f nm, 斜率=(%+.2f, %+.2f) nm/mm', ...
            spot.select_mode_used, spot.local_zero_nm, spot.local_tilt_x_nm_mm, spot.local_tilt_y_nm_mm), ...
         sprintf('边缘双阈值: 低 %.1f / 高 %.1f nm (局部 \\sigma = %.2f nm) | 修补NaN: %d', ...
            spot.edge_thr_nm, spot.thr_high_nm, spot.local_sigma_nm, spot.repaired_nan_count), ...
         sprintf('最大去除深度: %.1f nm | 等效 / 包络直径: %.2f / %.2f mm', ...
            spot.peak_depth_nm, 2 * spot.equiv_radius_mm, 2 * spot.outer_radius_mm), ...
         sprintf('单斑去除体积: %.4e mm^3 (%.1f \\times 10^3 \\mum^3)', ...
            spot.removal_vol_mm3, spot.removal_vol_mm3 * 1e6)}];
    text(0.03, 0.95, info_lines, 'Units', 'normalized', ...
        'VerticalAlignment', 'top', 'FontSize', 8.2, 'Interpreter', 'tex');
end

function Zc = cropCentered(Z, cx, cy, hw)
    [H, W] = size(Z);
    Zc = nan(2*hw + 1, 2*hw + 1);
    r1 = max(1, cy - hw); r2 = min(H, cy + hw);
    c1 = max(1, cx - hw); c2 = min(W, cx + hw);
    Zc((r1 - cy + hw + 1):(r2 - cy + hw + 1), (c1 - cx + hw + 1):(c2 - cx + hw + 1)) = Z(r1:r2, c1:c2);
end

function Zdet = removePlaneLS(Z, Xg, Yg)
    v = ~isnan(Z);
    A = [Xg(v), Yg(v), ones(nnz(v), 1)];
    coef = A \ Z(v);
    Zdet = Z;
    Zdet(v) = Z(v) - A * coef;
end

function Zs = smoothNaN(Z, sigma)
    v = ~isnan(Z);
    Z0 = Z;
    Z0(~v) = 0;
    num = imgaussfilt(Z0, sigma);
    den = imgaussfilt(double(v), sigma);
    Zs = num ./ den;
    Zs(~v) = nan;
end

function loss = evalRobustMatchLoss(params, Zr, Xr, Yr, Zmov, coords_mov, delta)
    tx = params(1); ty = params(2); th = params(3); sc = params(4);
    c = cosd(th); s = sind(th);
    dx = Xr - tx; dy = Yr - ty;
    Xm = sc * ( c * dx + s * dy);
    Ym = sc * (-s * dx + c * dy);
    Zm = interp2(coords_mov, coords_mov, Zmov, Xm, Ym, 'linear', nan);
    v = ~isnan(Zr) & ~isnan(Zm);
    if nnz(v) < 0.45 * nnz(~isnan(Zr))
        loss = 1e9;
        return;
    end
    d = Zm(v) - Zr(v);
    A = [Xr(v), Yr(v), ones(nnz(v), 1)];
    w = ones(size(d));
    for it = 1:4
        Aw = A .* w;
        coef = (Aw' * A) \ (Aw' * d);
        r = d - A * coef;
        ar = abs(r);
        w = ones(size(ar));
        idx = ar > delta;
        w(idx) = delta ./ ar(idx);
    end
    loss = mean(delta^2 * log(1 + (r / delta).^2));
end

function p = refineGaussNewtonIRLS(p0, Zr, Xr, Yr, Zmov, Gx_mov, Gy_mov, coords_mov, max_iter, allow_scale)
    % 联合优化 7 自由度（或 6 自由度）参数：[tx, ty, theta(rad), scale, plane_a, plane_b, plane_c]
    tx = p0(1);
    ty = p0(2);
    th = deg2rad(p0(3));
    sc = p0(4);

    c = cos(th); s = sin(th);
    dx = Xr - tx; dy = Yr - ty;
    Xm = sc * ( c * dx + s * dy);
    Ym = sc * (-s * dx + c * dy);
    Zm = interp2(coords_mov, coords_mov, Zmov, Xm, Ym, 'linear', nan);
    v = ~isnan(Zr) & ~isnan(Zm);
    A0 = [Xr(v), Yr(v), ones(nnz(v), 1)];
    plane = A0 \ (Zm(v) - Zr(v));

    lambda = 1e-3;
    for it = 1:max_iter
        c = cos(th); s = sin(th);
        dx = Xr - tx; dy = Yr - ty;
        U  =  c * dx + s * dy;
        V  = -s * dx + c * dy;
        Xm = sc * U;
        Ym = sc * V;

        Zm = interp2(coords_mov, coords_mov, Zmov, Xm, Ym, 'linear', nan);
        gx = interp2(coords_mov, coords_mov, Gx_mov, Xm, Ym, 'linear', nan);
        gy = interp2(coords_mov, coords_mov, Gy_mov, Xm, Ym, 'linear', nan);

        v = ~isnan(Zr) & ~isnan(Zm) & ~isnan(gx) & ~isnan(gy);
        if nnz(v) < 500
            break;
        end

        xv  = Xr(v); yv  = Yr(v);
        uv  = U(v);  vv  = V(v);
        xmv = Xm(v); ymv = Ym(v);
        gxv = gx(v); gyv = gy(v);

        r = Zm(v) - Zr(v) - (plane(1)*xv + plane(2)*yv + plane(3));

        s_mad = 1.4826 * median(abs(r));
        if it <= 3
            delta = max(2.0 * s_mad, 25);
            ar = abs(r);
            w = ones(size(ar));
            idx = ar > delta;
            w(idx) = delta ./ ar(idx);
        else
            c_tuk = max(4.685 * s_mad, 18);
            u_r = r / c_tuk;
            w = (abs(u_r) < 1) .* (1 - u_r.^2).^2;
        end

        J_tx = sc * (-gxv * c + gyv * s);
        J_ty = sc * (-gxv * s - gyv * c);
        J_th =  gxv .* ymv - gyv .* xmv;

        if allow_scale
            J_sc = gxv .* uv + gyv .* vv;
            J = [J_tx, J_ty, J_th, J_sc, -xv, -yv, -ones(size(xv))];
        else
            J = [J_tx, J_ty, J_th, -xv, -yv, -ones(size(xv))];
        end

        Jw = J .* w;
        H = Jw' * J;
        g = Jw' * r;

        H_damp = H + lambda * diag(max(diag(H), 1e-6));
        dp = -(H_damp \ g);

        % 单步限幅保护
        dp(1) = max(min(dp(1), 15), -15);
        dp(2) = max(min(dp(2), 15), -15);
        dp(3) = max(min(dp(3), deg2rad(3)), -deg2rad(3));

        tx = tx + dp(1);
        ty = ty + dp(2);
        th = th + dp(3);

        if allow_scale
            d_sc = max(min(dp(4), 0.03 * sc), -0.03 * sc);
            sc = max(min(sc + d_sc, 4.0), 0.25);
            plane = plane + dp(5:7);
            conv_sc = abs(d_sc) < 1e-5;
        else
            plane = plane + dp(4:6);
            conv_sc = true;
        end

        if abs(dp(1)) < 1e-3 && abs(dp(2)) < 1e-3 && abs(rad2deg(dp(3))) < 1e-4 && conv_sc
            break;
        end
    end

    p = [tx, ty, rad2deg(th), sc];
end

function plotSurface2D(x_mm, y_mm, Z, c_limits)
    h = imagesc(x_mm, y_mm, Z);
    set(h, 'AlphaData', ~isnan(Z));
    set(gca, 'YDir', 'normal', 'Color', [0.94, 0.94, 0.94]);
    axis image;
    colormap(gca, jet);
    if nargin >= 4 && numel(c_limits) == 2 && c_limits(2) > c_limits(1)
        clim(c_limits);
    end
    cb = colorbar;
    ylabel(cb, 'nm');
    xlabel('X (mm)');
    ylabel('Y (mm)');
end
