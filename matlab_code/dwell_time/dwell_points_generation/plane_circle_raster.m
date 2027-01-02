%% 平面圆形工件光栅轨迹与驻留点生成脚本
% 场景：平面圆形工件 + 严格限定在 stay_radius_mm 圆内的 G1 光滑光栅轨迹
% 流程（B 方案 - 脚本 1）：
%   1. 先在局部坐标系构造精确解析光栅几何轨迹 path_geom（直线扫描段 + 内切圆角弧 + 边界圆弧）
%      - 所有扫描行与换向圆弧严格满足 ||P - center|| <= stay_radius_mm（已含延拓，绝不越界）
%      - 当 0 < corner_radius_mm < line_spacing_mm/2 时：直线 -> 内切圆角弧(rf) -> 边界圆弧(R) -> 内切圆角弧(rf) -> 下一行
%      - 当 corner_radius_mm == line_spacing_mm/2 时：自动合并为与圆边界内切的 U 形半圆掉头
%      - 当 corner_radius_mm == 0 时：直线直接衔接边界圆弧
%      - 起止点直接落在 stay_radius_mm 圆周交点上
%   2. 按全局等弧长步长 dwell_step_mm 沿解析轨迹采样，生成有序驻留点序列 (x_stay_vec, y_stay_vec)
%   3. 执行越界、C0 连续性、G1 切线连续性与起止点边界校验
%   4. 输出 .mat 文件至 dwell_points_generation/ 目录，同时兼容 solve_dwell_time.m 与后续速度规划脚本
%
% 输出变量：
%   x_stay_vec   : N × 1 double 列向量，按真实轨迹顺序排列的驻留点 X 坐标（mm）
%   y_stay_vec   : N × 1 double 列向量，按真实轨迹顺序排列的驻留点 Y 坐标（mm）
%   stay_grid    : 兼容结构体（is_grid = false）
%   stay_info    : 元数据结构体（兼容 solve_dwell_time.m 的全部字段 + 光栅参数统计）
%   path_geom    : M × 1 解析几何图元结构体数组（供后续速度规划与 1 ms 精确重采样使用）
%   path_samples : 驻留点沿路径元数据结构体（累计弧长、所在图元、阶段标记、切向量、曲率）

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end

% --- 1) 核心几何与采样参数（单位：mm） ---
stay_radius_mm   = 25.0;    % 轨迹可运行区域半径（已含延拓，硬边界约束，轨迹与驻留点均不可超出）
line_spacing_mm  = 1.0;     % 光栅行距 d (mm)
dwell_step_mm    = 1.0;     % 沿轨迹驻留点等弧长间距 ds (mm)
corner_radius_mm = 0.5;     % 拐角内切圆角半径 rf (mm)，必须满足 0 <= rf <= line_spacing_mm / 2

% --- 2) 光栅排布与方向控制参数 ---
center_xy_mm       = [0.0, 0.0]; % 驻留区圆心 (x0, y0) (mm)
scan_angle_deg     = 0.0;        % 主扫描方向角 (°)：0=沿X往返，90=沿Y往返，支持任意角度
line_align_mode    = 'center';   % 行对齐方式：'center'(过圆心奇数行) / 'half_step'(半行距对称偶数行)
start_corner       = 'BL';       % 局部坐标系起始角：'BL'(左下) / 'BR'(右下) / 'TL'(左上) / 'TR'(右上)
min_line_length_mm = 2.0;        % 最外侧扫描行允许的最短弦长 (mm)，过滤圆顶/圆底退化极短行

% --- 3) 绘图参考圆（仅用于可视化对比，不参与几何约束） ---
workpiece_radius_mm = 25.0; % 工件物理参考半径 (mm)，设 <= 0 不绘制
ctrl_radius_mm      = 20.0; % 有效控制口径参考半径 (mm)，设 <= 0 不绘制

% --- 4) 输出保存与绘图选项 ---
save_mat_file = true;       % 是否保存为 .mat 文件
output_dir    = script_dir; % 默认输出到 dwell_points_generation/ 目录
output_prefix = '';         % 留空 '' 时按核心参数自动命名
show_plot     = true;       % 是否绘制全局轨迹与拐角局部放大预览图

%% ========================== 2. 参数合法性校验 ==========================
assert(isscalar(stay_radius_mm) && stay_radius_mm > 0, 'stay_radius_mm 必须为正标量');
assert(isscalar(line_spacing_mm) && line_spacing_mm > 0, 'line_spacing_mm 必须为正标量');
assert(isscalar(dwell_step_mm) && dwell_step_mm > 0, 'dwell_step_mm 必须为正标量');
assert(isscalar(corner_radius_mm) && corner_radius_mm >= 0, 'corner_radius_mm 必须 >= 0');
assert(numel(center_xy_mm) == 2 && all(isfinite(center_xy_mm)), 'center_xy_mm 必须为 2 元有限向量');
assert(isscalar(scan_angle_deg) && isfinite(scan_angle_deg), 'scan_angle_deg 必须为有限标量');
assert(isscalar(min_line_length_mm) && min_line_length_mm >= 0, 'min_line_length_mm 必须 >= 0');

% 严格限制拐角圆角半径不超过光栅行距的一半（超过则直接报错）
max_corner_radius_mm = line_spacing_mm / 2.0;
if corner_radius_mm > max_corner_radius_mm + 1e-12
    error(['拐角圆角半径 corner_radius_mm (%.6g mm) 超过几何上限 line_spacing_mm / 2 (%.6g mm)！\n' ...
           '在相邻行不交叉且不超出 stay_radius_mm 的约束下，请将 corner_radius_mm 设为 <= %.6g mm，或增大 line_spacing_mm。'], ...
        corner_radius_mm, max_corner_radius_mm, max_corner_radius_mm);
end
rf = min(corner_radius_mm, max_corner_radius_mm);

assert(line_spacing_mm < 2.0 * stay_radius_mm, ...
    'line_spacing_mm (%.4g) 过大，无法在 R=%.4g mm 圆内生成有效扫描行', line_spacing_mm, stay_radius_mm);

valid_align = {'center', 'half_step'};
assert(any(strcmpi(line_align_mode, valid_align)), ...
    '不支持的 line_align_mode: %s（可选 ''center'' 或 ''half_step''）', line_align_mode);

valid_corner = {'BL', 'BR', 'TL', 'TR'};
assert(any(strcmpi(start_corner, valid_corner)), ...
    '不支持的 start_corner: %s（可选 ''BL'' / ''BR'' / ''TL'' / ''TR''）', start_corner);

%% ========================== 3. 生成扫描行坐标 ==========================
R = double(stay_radius_mm);
d = double(line_spacing_mm);

if strcmpi(line_align_mode, 'center')
    n_max = floor((R - 1e-9) / d);
    v_cand = (-n_max : n_max).' * d;
else
    n_max = floor((R - 1e-9) / d - 0.5);
    v_cand = ((-n_max - 0.5) : (n_max + 0.5)).' * d;
end

% 严格剔除圆外/切点行，以及弦长小于 min_line_length_mm 的极边短行
in_circle = abs(v_cand) < (R - 1e-9);
v_cand = v_cand(in_circle);
chord_len = 2.0 * sqrt(max(R^2 - v_cand.^2, 0.0));
keep_line = chord_len >= (min_line_length_mm - 1e-12);
v_lines = v_cand(keep_line);

num_lines = numel(v_lines);
assert(num_lines >= 1, ...
    '当前参数下未生成任何有效扫描行，请检查 stay_radius_mm、line_spacing_mm 与 min_line_length_mm');

%% ========================== 4. 构造解析光栅几何轨迹 ==========================
% 先在局部坐标系 (u, v) 按 BL（左下起扫、向 +u 扫、向 +v 换行）构造解析图元
path_geom_local = buildLocalRasterSegments(R, d, rf, v_lines);

% 应用起始角镜像、主扫描角旋转与圆心平移，并写入累计弧长区间
path_geom = transformPathGeom(path_geom_local, upper(start_corner), scan_angle_deg, center_xy_mm(:).');
[path_geom, total_length_mm] = finalizeArcLengths(path_geom);

%% ========================== 5. 沿解析轨迹全局等弧长采样驻留点 ==========================
[x_stay_vec, y_stay_vec, path_samples] = samplePathUniform(path_geom, dwell_step_mm);
n_stay = numel(x_stay_vec);

%% ========================== 6. 严格几何与连续性自检 ==========================
cx = center_xy_mm(1);
cy = center_xy_mm(2);

% 6.1 驻留点半径校验
r_stay = hypot(x_stay_vec - cx, y_stay_vec - cy);
max_r_stay = max(r_stay);
assert(max_r_stay <= R + 1e-9, ...
    '驻留点超出 stay_radius_mm 边界！max_r = %.9f mm > R = %.9f mm', max_r_stay, R);

% 6.2 解析轨迹高密度加密点半径校验（确保圆弧中间也不越界）
dense_step = min([0.05, dwell_step_mm / 5.0, max(rf / 10.0, 1e-3)]);
[x_dense, y_dense] = samplePathDense(path_geom, dense_step);
max_r_geom = max(hypot(x_dense - cx, y_dense - cy));
assert(max_r_geom <= R + 1e-9, ...
    '解析轨迹超出 stay_radius_mm 边界！max_r = %.9f mm > R = %.9f mm', max_r_geom, R);

% 6.3 起止点落在圆周交点校验
r_start = hypot(x_stay_vec(1) - cx, y_stay_vec(1) - cy);
r_end   = hypot(x_stay_vec(end) - cx, y_stay_vec(end) - cy);
assert(abs(r_start - R) < 1e-9 && abs(r_end - R) < 1e-9, ...
    '起止点未严格落在圆周交点：r_start=%.9f, r_end=%.9f, R=%.9f', r_start, r_end, R);

% 6.4 相邻图元 C0 位置连续性与 G1 切线连续性校验
[max_pos_gap_mm, max_tan_gap_deg] = checkPathContinuity(path_geom);
assert(max_pos_gap_mm < 1e-9, ...
    '轨迹图元连接处存在位置间断：max_pos_gap = %.3e mm', max_pos_gap_mm);
if rf > 0
    assert(max_tan_gap_deg < 1e-4, ...
        '轨迹图元连接处存在切线不连续：max_tan_gap = %.3e deg', max_tan_gap_deg);
end

%% ========================== 7. 打包元数据并保存 .mat ==========================
stay_grid = struct();
stay_grid.is_grid = false;

nominal_step_mm = sqrt(d * path_samples.actual_step_mm);

stay_info = struct();
stay_info.pattern_mode         = 'plane_circle_raster';
stay_info.region_shape         = 'circle';
stay_info.center_xy_mm         = center_xy_mm(:).';
stay_info.stay_radius_mm       = R;
stay_info.max_actual_radius_mm = max_r_stay;
stay_info.max_geom_radius_mm   = max_r_geom;
stay_info.workpiece_radius_mm  = workpiece_radius_mm;
stay_info.ctrl_radius_mm       = ctrl_radius_mm;
stay_info.num_points           = n_stay;
stay_info.nominal_step_mm      = nominal_step_mm;
stay_info.dwell_step_mm        = dwell_step_mm;
stay_info.actual_dwell_step_mm = path_samples.actual_step_mm;
stay_info.line_spacing_mm      = d;
stay_info.corner_radius_mm     = rf;
stay_info.scan_angle_deg       = scan_angle_deg;
stay_info.line_align_mode      = lower(line_align_mode);
stay_info.start_corner         = upper(start_corner);
stay_info.min_line_length_mm   = min_line_length_mm;
stay_info.num_lines            = num_lines;
stay_info.num_segments         = numel(path_geom);
stay_info.total_length_mm      = total_length_mm;
stay_info.is_ordered_path      = true;
stay_info.max_pos_gap_mm       = max_pos_gap_mm;
stay_info.max_tan_gap_deg      = max_tan_gap_deg;
stay_info.created_at           = datestr(now, 'yyyy-mm-dd HH:MM:SS');

% 统计各类图元长度占比
len_all   = [path_geom.length];
stage_all = {path_geom.stage};
len_scan  = sum(len_all(strcmp(stage_all, 'scan')));
len_turn  = total_length_mm - len_scan;
n_scan_pts = sum(path_samples.stage_id_vec == 1);
n_turn_pts = n_stay - n_scan_pts;

fprintf('================ 平面圆形光栅驻留点生成汇总 ================\n');
fprintf('  区域中心与半径 : center=(%.2f, %.2f) mm | stay_radius=%.3f mm\n', cx, cy, R);
fprintf('  光栅几何参数   : 行距=%.3f mm | 扫描行数=%d | 圆角半径=%.3f mm (上限 %.3f mm)\n', ...
    d, num_lines, rf, max_corner_radius_mm);
fprintf('  方向与对齐     : 扫描角=%.1f° | 对齐=%s | 起始角=%s | 最短弦长阈值=%.2f mm\n', ...
    scan_angle_deg, stay_info.line_align_mode, stay_info.start_corner, min_line_length_mm);
fprintf('  轨迹总长       : %.2f mm (扫描段 %.2f mm [%.1f%%] + 换向段 %.2f mm [%.1f%%])\n', ...
    total_length_mm, len_scan, len_scan / total_length_mm * 100, ...
    len_turn, len_turn / total_length_mm * 100);
fprintf('  驻留点采样     : N=%d (扫描段 %d + 换向段 %d) | 目标步长=%.4f mm -> 实际等弧长=%.6f mm\n', ...
    n_stay, n_scan_pts, n_turn_pts, dwell_step_mm, path_samples.actual_step_mm);
fprintf('  硬约束自检     : max_r(驻留点)=%.6f mm | max_r(解析轨迹)=%.6f mm | <= %.3f mm [PASS]\n', ...
    max_r_stay, max_r_geom, R);
fprintf('  连续性自检     : C0 最大间隙=%.2e mm | G1 最大切向角差=%.2e° [%s]\n', ...
    max_pos_gap_mm, max_tan_gap_deg, ternaryStr(rf > 0, 'G1 PASS', 'rf=0 无圆角'));
fprintf('  起止点坐标     : 起点=(%.3f, %.3f) | 终点=(%.3f, %.3f)\n', ...
    x_stay_vec(1), y_stay_vec(1), x_stay_vec(end), y_stay_vec(end));
fprintf('============================================================\n');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        r_str  = fmtNumToken(R);
        d_str  = fmtNumToken(d);
        s_str  = fmtNumToken(dwell_step_mm);
        rf_str = fmtNumToken(rf);
        output_prefix = sprintf('dwell_points_plane_circle_raster_R%smm_d%smm_s%smm_rf%smm', ...
            r_str, d_str, s_str, rf_str);
        if abs(scan_angle_deg) > 1e-9
            output_prefix = sprintf('%s_ang%sdeg', output_prefix, fmtNumToken(scan_angle_deg));
        end
    end
    out_filepath = fullfile(output_dir, [output_prefix, '.mat']);
    save(out_filepath, 'x_stay_vec', 'y_stay_vec', 'stay_grid', 'stay_info', ...
        'path_geom', 'path_samples');
    fprintf('已保存驻留点与解析轨迹文件: %s\n', out_filepath);
end

%% ========================== 8. 可视化预览（全局 + 拐角局部放大） ==========================
if show_plot
    fig = figure('Name', '平面圆形光栅轨迹与驻留点预览', 'Color', 'w', 'Position', [80, 90, 1280, 580]);
    tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('平面圆形光栅轨迹 [R=%.1fmm | 行距=%.2fmm | 步长=%.2fmm | 圆角=%.2fmm | N=%d]', ...
        R, d, dwell_step_mm, rf, n_stay), 'FontWeight', 'bold');

    th_ref = linspace(0, 2 * pi, 721);

    % --- 左图：全局轨迹与驻留点 ---
    ax1 = nexttile(tl);
    hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on'); axis(ax1, 'equal');

    plotGeomByStage(ax1, path_geom, dense_step);
    plot(ax1, x_stay_vec, y_stay_vec, 'k.', 'MarkerSize', 6, ...
        'DisplayName', sprintf('驻留点 (N=%d)', n_stay));
    plot(ax1, x_stay_vec(1), y_stay_vec(1), '^', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.10 0.72 0.25], 'MarkerEdgeColor', 'k', 'DisplayName', '起点');
    plot(ax1, x_stay_vec(end), y_stay_vec(end), 's', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.88 0.18 0.18], 'MarkerEdgeColor', 'k', 'DisplayName', '终点');

    plot(ax1, cx + R * cos(th_ref), cy + R * sin(th_ref), 'k--', 'LineWidth', 1.2, ...
        'DisplayName', sprintf('轨迹边界 R=%.1f mm', R));
    if ctrl_radius_mm > 0
        plot(ax1, cx + ctrl_radius_mm * cos(th_ref), cy + ctrl_radius_mm * sin(th_ref), ...
            'g-.', 'LineWidth', 1.2, 'DisplayName', sprintf('控制口径 R=%.1f mm', ctrl_radius_mm));
    end
    if workpiece_radius_mm > 0 && abs(workpiece_radius_mm - R) > 1e-6
        plot(ax1, cx + workpiece_radius_mm * cos(th_ref), cy + workpiece_radius_mm * sin(th_ref), ...
            'r:', 'LineWidth', 1.4, 'DisplayName', sprintf('工件参考 R=%.1f mm', workpiece_radius_mm));
    end
    hold(ax1, 'off');

    lim = max([R, workpiece_radius_mm, ctrl_radius_mm]) * 1.12;
    xlim(ax1, [cx - lim, cx + lim]);
    ylim(ax1, [cy - lim, cy + lim]);
    xlabel(ax1, 'X (mm)'); ylabel(ax1, 'Y (mm)');
    title(ax1, sprintf('全局轨迹与驻留点 (总长 %.1f mm)', total_length_mm));
    legend(ax1, 'Location', 'best');

    % --- 右图：拐角局部放大 ---
    ax2 = nexttile(tl);
    hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on'); axis(ax2, 'equal');

    plotGeomByStage(ax2, path_geom, min(dense_step, 0.02));
    plot(ax2, x_stay_vec, y_stay_vec, 'ko', 'MarkerSize', 4.5, 'MarkerFaceColor', 'y', ...
        'DisplayName', '驻留点');
    plot(ax2, cx + R * cos(th_ref), cy + R * sin(th_ref), 'k--', 'LineWidth', 1.3, ...
        'DisplayName', sprintf('硬边界 R=%.1f mm', R));

    % 自动选取靠近圆心高度附近的一个代表性换向拐角进行放大展示
    zoom_center = pickRepresentativeTurnCenter(path_geom, center_xy_mm(:).');
    zoom_half   = max([2.5 * d, 4.0 * max(rf, 0.25), 2.5 * dwell_step_mm]);
    xlim(ax2, [zoom_center(1) - zoom_half, zoom_center(1) + zoom_half]);
    ylim(ax2, [zoom_center(2) - zoom_half, zoom_center(2) + zoom_half]);
    hold(ax2, 'off');

    xlabel(ax2, 'X (mm)'); ylabel(ax2, 'Y (mm)');
    title(ax2, sprintf('拐角局部放大 (rf=%.3f mm, d=%.3f mm)', rf, d));
    legend(ax2, 'Location', 'best');
end

%% ========================== 本地核心函数 ==========================

function segs = buildLocalRasterSegments(R, d, rf, v_lines)
    % 在局部坐标系 (u, v) 中构造 BL 方向光栅解析图元：
    %   奇数行沿 +u 扫描、在 +u 边界逆时针换行；
    %   偶数行沿 -u 扫描、在 -u 边界顺时针换行。
    K = numel(v_lines);
    seg_cell = cell(4 * K, 1);
    cnt = 0;

    for k = 1:K
        vk = v_lines(k);
        dir_u = 1;
        if mod(k, 2) == 0
            dir_u = -1;
        end

        % 1) 确定当前扫描行起止点的 u 坐标
        if k == 1
            % 第一行起点：直接落在圆周交点上
            u_start = -dir_u * sqrt(max(R^2 - vk^2, 0.0));
        else
            % 承接上一行向上转入的圆角终点（圆角圆心在 vk - rf 处）
            cv_in = vk - rf;
            u_start = -dir_u * sqrt(max((R - rf)^2 - cv_in^2, 0.0));
        end

        if k == K
            % 最后一行终点：直接落在圆周交点上
            u_end = dir_u * sqrt(max(R^2 - vk^2, 0.0));
        else
            % 衔接向下一行转出的圆角起点（圆角圆心在 vk + rf 处）
            cv_out = vk + rf;
            u_end = dir_u * sqrt(max((R - rf)^2 - cv_out^2, 0.0));
        end

        % 写入扫描直线段
        if abs(u_end - u_start) > 1e-12
            cnt = cnt + 1;
            seg_cell{cnt} = makeLineSeg([u_start, vk], [u_end, vk], 'scan', k);
        end

        % 2) 若非最后一行，构造行 k -> 行 k+1 的边界换向段
        if k < K
            vk_next = v_lines(k + 1);
            cv1 = vk + rf;
            cv2 = vk_next - rf;
            cu1 = dir_u * sqrt(max((R - rf)^2 - cv1^2, 0.0));
            cu2 = dir_u * sqrt(max((R - rf)^2 - cv2^2, 0.0));

            if dir_u > 0
                % 右侧换向（逆时针 CCW）：角度范围 (-pi/2, +pi/2)
                alpha1 = atan2(cv1, cu1);
                alpha2 = atan2(cv2, cu2);

                if rf > 0
                    if abs(d - 2.0 * rf) <= 1e-12
                        % rf == d/2：两段圆角合并为单个内切 U 形半圆
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu1, cv1], rf, -pi / 2, pi / 2, 'fillet', k);
                    else
                        % 离行圆角弧
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu1, cv1], rf, -pi / 2, alpha1, 'fillet', k);
                        % 外边界圆弧
                        if R * (alpha2 - alpha1) > 1e-12
                            cnt = cnt + 1;
                            seg_cell{cnt} = makeArcSeg([0.0, 0.0], R, alpha1, alpha2, 'boundary_arc', k);
                        end
                        % 入行圆角弧
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu2, cv2], rf, alpha2, pi / 2, 'fillet', k);
                    end
                else
                    % rf == 0：直接沿外边界圆弧过渡
                    if R * (alpha2 - alpha1) > 1e-12
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([0.0, 0.0], R, alpha1, alpha2, 'boundary_arc', k);
                    end
                end
            else
                % 左侧换向（顺时针 CW）：角度展开至 (pi/2, 3*pi/2)
                alpha1 = unwrapLeftAngle(atan2(cv1, cu1));
                alpha2 = unwrapLeftAngle(atan2(cv2, cu2));

                if rf > 0
                    if abs(d - 2.0 * rf) <= 1e-12
                        % rf == d/2：两段圆角合并为单个内切 U 形半圆（CW）
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu1, cv1], rf, 3 * pi / 2, pi / 2, 'fillet', k);
                    else
                        % 离行圆角弧（CW）
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu1, cv1], rf, 3 * pi / 2, alpha1, 'fillet', k);
                        % 外边界圆弧（CW）
                        if R * abs(alpha2 - alpha1) > 1e-12
                            cnt = cnt + 1;
                            seg_cell{cnt} = makeArcSeg([0.0, 0.0], R, alpha1, alpha2, 'boundary_arc', k);
                        end
                        % 入行圆角弧（CW）
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([cu2, cv2], rf, alpha2, pi / 2, 'fillet', k);
                    end
                else
                    % rf == 0：直接沿外边界圆弧过渡（CW）
                    if R * abs(alpha2 - alpha1) > 1e-12
                        cnt = cnt + 1;
                        seg_cell{cnt} = makeArcSeg([0.0, 0.0], R, alpha1, alpha2, 'boundary_arc', k);
                    end
                end
            end
        end
    end

    segs = vertcat(seg_cell{1:cnt});
end

function ang = unwrapLeftAngle(ang)
    % 将左半平面角度 (-pi, -pi/2) 映射到 (pi, 3*pi/2)，保证从下到上单调递减
    if ang < 0
        ang = ang + 2.0 * pi;
    end
end

function seg = makeLineSeg(p1, p2, stage, line_id)
    seg = struct();
    seg.type        = 'line';
    seg.stage       = stage;
    seg.line_id     = line_id;
    seg.p_start     = p1(:).';
    seg.p_end       = p2(:).';
    seg.center      = [NaN, NaN];
    seg.radius      = Inf;
    seg.theta_start = NaN;
    seg.theta_end   = NaN;
    seg.length      = hypot(p2(1) - p1(1), p2(2) - p1(2));
    seg.s_start     = 0.0;
    seg.s_end       = 0.0;
end

function seg = makeArcSeg(center, radius, th1, th2, stage, line_id)
    p1 = center + radius * [cos(th1), sin(th1)];
    p2 = center + radius * [cos(th2), sin(th2)];
    seg = struct();
    seg.type        = 'arc';
    seg.stage       = stage;
    seg.line_id     = line_id;
    seg.p_start     = p1(:).';
    seg.p_end       = p2(:).';
    seg.center      = center(:).';
    seg.radius      = radius;
    seg.theta_start = th1;
    seg.theta_end   = th2;
    seg.length      = radius * abs(th2 - th1);
    seg.s_start     = 0.0;
    seg.s_end       = 0.0;
end

function segs_out = transformPathGeom(segs, start_corner, scan_angle_deg, center_xy)
    % 按 start_corner 镜像局部坐标，再绕原点旋转 scan_angle_deg 并平移到 center_xy
    mirror_u = strcmp(start_corner, 'BR') || strcmp(start_corner, 'TR');
    mirror_v = strcmp(start_corner, 'TL') || strcmp(start_corner, 'TR');

    phi = deg2rad(scan_angle_deg);
    c_phi = cos(phi);
    s_phi = sin(phi);
    R_mat = [c_phi, -s_phi; s_phi, c_phi];

    segs_out = segs;
    for i = 1:numel(segs)
        s = segs(i);

        % 1) 镜像
        p1 = s.p_start;
        p2 = s.p_end;
        if mirror_u
            p1(1) = -p1(1);
            p2(1) = -p2(1);
        end
        if mirror_v
            p1(2) = -p1(2);
            p2(2) = -p2(2);
        end

        if strcmp(s.type, 'arc')
            cc = s.center;
            th1 = s.theta_start;
            th2 = s.theta_end;
            if mirror_u
                cc(1) = -cc(1);
                th1 = pi - th1;
                th2 = pi - th2;
            end
            if mirror_v
                cc(2) = -cc(2);
                th1 = -th1;
                th2 = -th2;
            end

            % 2) 旋转 + 平移
            cc_w = (R_mat * cc.').' + center_xy;
            th1_w = th1 + phi;
            th2_w = th2 + phi;

            s.center      = cc_w;
            s.theta_start = th1_w;
            s.theta_end   = th2_w;
            s.p_start     = cc_w + s.radius * [cos(th1_w), sin(th1_w)];
            s.p_end       = cc_w + s.radius * [cos(th2_w), sin(th2_w)];
            s.length      = s.radius * abs(th2_w - th1_w);
        else
            % 2) 旋转 + 平移
            s.p_start = (R_mat * p1.').' + center_xy;
            s.p_end   = (R_mat * p2.').' + center_xy;
            s.length  = hypot(s.p_end(1) - s.p_start(1), s.p_end(2) - s.p_start(2));
        end

        segs_out(i) = s;
    end
end

function [segs, total_len] = finalizeArcLengths(segs)
    s_acc = 0.0;
    for i = 1:numel(segs)
        segs(i).s_start = s_acc;
        s_acc = s_acc + segs(i).length;
        segs(i).s_end = s_acc;
    end
    total_len = s_acc;
end

function [x_vec, y_vec, samples] = samplePathUniform(segs, dwell_step_mm)
    % 沿解析轨迹全局等弧长采样，保证首尾点严格落在轨迹起止点上
    total_len = segs(end).s_end;
    assert(total_len > 0, '轨迹总长度为 0');

    n_intervals = max(1, round(total_len / dwell_step_mm));
    s_query = linspace(0.0, total_len, n_intervals + 1).';
    actual_step = total_len / n_intervals;

    [x_vec, y_vec, seg_idx, stage_id, line_id, tx, ty, kappa] = evalPathAtArcLengths(segs, s_query);

    samples = struct();
    samples.s_stay_vec     = s_query;
    samples.seg_idx_vec    = seg_idx;
    samples.stage_id_vec   = stage_id;  % 1=scan, 2=fillet, 3=boundary_arc
    samples.stage_legend   = {'1=scan', '2=fillet', '3=boundary_arc'};
    samples.line_id_vec    = line_id;
    samples.tx_vec         = tx;
    samples.ty_vec         = ty;
    samples.kappa_vec      = kappa;     % 有符号曲率 (1/mm)
    samples.actual_step_mm = actual_step;
end

function [x_vec, y_vec] = samplePathDense(segs, step_mm)
    total_len = segs(end).s_end;
    n_pts = max(2, ceil(total_len / max(step_mm, 1e-4)) + 1);
    s_query = linspace(0.0, total_len, n_pts).';
    [x_vec, y_vec] = evalPathAtArcLengths(segs, s_query);
end

function [x_vec, y_vec, seg_idx, stage_id, line_id, tx, ty, kappa] = evalPathAtArcLengths(segs, s_query)
    % 给定单调递增的弧长查询向量 s_query，解析求取坐标、切向量与曲率
    N = numel(s_query);
    M = numel(segs);

    x_vec    = zeros(N, 1);
    y_vec    = zeros(N, 1);
    seg_idx  = zeros(N, 1);
    stage_id = zeros(N, 1);
    line_id  = zeros(N, 1);
    tx       = zeros(N, 1);
    ty       = zeros(N, 1);
    kappa    = zeros(N, 1);

    j = 1;
    for k = 1:N
        sk = s_query(k);
        while j < M && sk > segs(j).s_end
            j = j + 1;
        end

        s = segs(j);
        local_s = min(max(sk - s.s_start, 0.0), s.length);
        u_frac = local_s / max(s.length, eps);

        if strcmp(s.type, 'line')
            dp = s.p_end - s.p_start;
            p  = s.p_start + u_frac * dp;
            t_vec = dp / max(s.length, eps);
            kap = 0.0;
        else
            dth = s.theta_end - s.theta_start;
            th  = s.theta_start + u_frac * dth;
            p   = s.center + s.radius * [cos(th), sin(th)];
            sgn = sign(dth);
            if sgn == 0, sgn = 1; end
            t_vec = sgn * [-sin(th), cos(th)];
            kap = sgn / s.radius;
        end

        x_vec(k)   = p(1);
        y_vec(k)   = p(2);
        seg_idx(k) = j;
        line_id(k) = s.line_id;
        tx(k)      = t_vec(1);
        ty(k)      = t_vec(2);
        kappa(k)   = kap;

        if strcmp(s.stage, 'scan')
            stage_id(k) = 1;
        elseif strcmp(s.stage, 'fillet')
            stage_id(k) = 2;
        else
            stage_id(k) = 3;
        end
    end
end

function [max_pos_gap, max_tan_gap_deg] = checkPathContinuity(segs)
    max_pos_gap = 0.0;
    max_tan_gap_deg = 0.0;
    for i = 1:(numel(segs) - 1)
        s1 = segs(i);
        s2 = segs(i + 1);
        pos_gap = hypot(s1.p_end(1) - s2.p_start(1), s1.p_end(2) - s2.p_start(2));
        max_pos_gap = max(max_pos_gap, pos_gap);

        t1 = getSegTangent(s1, true);
        t2 = getSegTangent(s2, false);
        c_val = min(max(dot(t1, t2), -1.0), 1.0);
        ang_deg = rad2deg(acos(c_val));
        max_tan_gap_deg = max(max_tan_gap_deg, ang_deg);
    end
end

function t_vec = getSegTangent(s, at_end)
    if strcmp(s.type, 'line')
        dp = s.p_end - s.p_start;
        t_vec = dp / max(hypot(dp(1), dp(2)), eps);
    else
        dth = s.theta_end - s.theta_start;
        sgn = sign(dth);
        if sgn == 0, sgn = 1; end
        if at_end
            th = s.theta_end;
        else
            th = s.theta_start;
        end
        t_vec = sgn * [-sin(th), cos(th)];
    end
end

function plotGeomByStage(ax, segs, step_mm)
    % 按阶段分色绘制解析轨迹（扫描段蓝色，圆角/边界换向段橙色）
    scan_x = []; scan_y = [];
    turn_x = []; turn_y = [];

    for i = 1:numel(segs)
        s = segs(i);
        if strcmp(s.type, 'line')
            px = [s.p_start(1); s.p_end(1); NaN];
            py = [s.p_start(2); s.p_end(2); NaN];
        else
            n_sub = max(12, ceil(s.length / max(step_mm, 1e-3)) + 1);
            th = linspace(s.theta_start, s.theta_end, n_sub).';
            px = [s.center(1) + s.radius * cos(th); NaN];
            py = [s.center(2) + s.radius * sin(th); NaN];
        end

        if strcmp(s.stage, 'scan')
            scan_x = [scan_x; px]; %#ok<AGROW>
            scan_y = [scan_y; py]; %#ok<AGROW>
        else
            turn_x = [turn_x; px]; %#ok<AGROW>
            turn_y = [turn_y; py]; %#ok<AGROW>
        end
    end

    if ~isempty(scan_x)
        plot(ax, scan_x, scan_y, '-', 'Color', [0.12 0.45 0.85], 'LineWidth', 1.2, ...
            'DisplayName', '扫描直线段');
    end
    if ~isempty(turn_x)
        plot(ax, turn_x, turn_y, '-', 'Color', [0.92 0.45 0.10], 'LineWidth', 1.4, ...
            'DisplayName', '换向圆角/边界弧');
    end
end

function p_center = pickRepresentativeTurnCenter(segs, fallback_xy)
    % 自动选取最靠近中间行的一个换向拐角点作为局部放大中心
    turn_idx = find(~strcmp({segs.stage}, 'scan'));
    if isempty(turn_idx)
        p_center = segs(1).p_end;
        return;
    end
    pick = turn_idx(ceil(numel(turn_idx) / 2));
    s = segs(pick);
    p_center = 0.5 * (s.p_start + s.p_end);
    if any(isnan(p_center))
        p_center = fallback_xy;
    end
end

function tok = fmtNumToken(val)
    tok = strrep(sprintf('%.4g', val), '.', 'p');
    tok = strrep(tok, '-', 'm');
end

function s = ternaryStr(cond, str_true, str_false)
    if cond
        s = str_true;
    else
        s = str_false;
    end
end
