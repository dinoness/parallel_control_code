%% 驻留点生成脚本
% 功能：
%   独立生成抛光驻留点坐标集合 (x_stay_vec, y_stay_vec)，与初始面形网格和去除函数网格解耦。
%   默认生成以工件中心为原点的规则二维网格（圆形裁剪），同时支持矩形裁剪和阿基米德螺旋排布。
%
% 输出变量（同时可选保存为 .mat 文件供 solve_dwell_time.m 读取）：
%   x_stay_vec : N × 1 double 列向量，所有有效驻留点 X 坐标（单位：mm）
%   y_stay_vec : N × 1 double 列向量，所有有效驻留点 Y 坐标（单位：mm）
%   stay_grid  : 结构体，若为规则网格则记录网格向量、逻辑掩膜与线性索引映射，便于还原二维 T_grid
%   stay_info  : 元数据结构体，包含排布模式、区域半径、步长、点数等配置

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end

% --- 1) 排布模式 ---
%   'grid'   - 规则二维光栅网格（默认，便于后续弓字形轨迹扫描）
%   'spiral' - 阿基米德螺旋线等弧长驻留点（可选）
pattern_mode = 'grid';

% --- 2) 区域范围与中心（单位：mm） ---
center_xy_mm       = [0.0, 0.0]; % 驻留区中心 (x0, y0)
workpiece_radius_mm = 25.0;      % 工件参考物理半径（仅用于绘图参考虚线，不约束点集）

region_shape   = 'circle';       % 仅 'grid' 模式生效：'circle'（圆形）或 'rect'（矩形）
stay_radius_mm = 25.0;           % 驻留区半径（圆形模式或螺旋模式）：
                                 %   = 25.0 mm：不延拓（磨头中心不滑出工件边缘）
                                 %   < 25.0 mm：向内收缩留安全边距（如 21.0）
                                 %   > 25.0 mm：向外延拓（如 28.0）
rect_half_xy_mm = [25.0, 25.0];  % 仅 region_shape='rect' 生效：[半宽X, 半高Y] (mm)

% --- 3) 步长参数（单位：mm，可自由调整） ---
% 'grid' 模式参数
stay_step_x_mm = 1.0;            % X 方向驻留点间距 (mm)
stay_step_y_mm = 1.0;            % Y 方向驻留点间距 (mm)

% 'spiral' 模式参数（仅 pattern_mode='spiral' 生效）
spiral_pitch_mm    = 1.0;        % 螺旋径向螺距 (mm)
spiral_arc_step_mm = 1.0;        % 沿螺旋线弧长步长 (mm)

% --- 4) 输出保存与绘图选项 ---
save_mat_file = true;            % 是否保存为 .mat 文件供 solve_dwell_time.m 加载
output_dir    = script_dir;
output_prefix = '';              % 输出前缀（留空 '' 时按模式/半径/步长自动命名）
show_plot     = true;            % 是否绘制驻留点分布预览图

%% ========================== 2. 生成驻留点集合 ==========================
stay_grid = struct();
stay_grid.is_grid = false;

switch lower(pattern_mode)
    case 'grid'
        assert(stay_step_x_mm > 0 && stay_step_y_mm > 0, '网格步长必须 > 0');

        if strcmpi(region_shape, 'circle')
            assert(stay_radius_mm > 0, 'stay_radius_mm 必须 > 0');
            half_x = stay_radius_mm;
            half_y = stay_radius_mm;
        elseif strcmpi(region_shape, 'rect')
            assert(all(rect_half_xy_mm > 0), 'rect_half_xy_mm 必须 > 0');
            half_x = rect_half_xy_mm(1);
            half_y = rect_half_xy_mm(2);
        else
            error('不支持的 region_shape: %s（可选 ''circle'' 或 ''rect''）', region_shape);
        end

        % 关于中心严格对称构建网格，确保中心点落在网格节点上
        nx_half = floor(half_x / stay_step_x_mm + 1e-12);
        ny_half = floor(half_y / stay_step_y_mm + 1e-12);
        x_vec = center_xy_mm(1) + (-nx_half : nx_half) * stay_step_x_mm;
        y_vec = center_xy_mm(2) + (-ny_half : ny_half) * stay_step_y_mm;
        [Xg, Yg] = meshgrid(x_vec, y_vec);

        if strcmpi(region_shape, 'circle')
            mask = ((Xg - center_xy_mm(1)).^2 + (Yg - center_xy_mm(2)).^2) <= (stay_radius_mm + 1e-12)^2;
        else
            mask = true(size(Xg));
        end

        linear_idx = find(mask);
        assert(~isempty(linear_idx), '当前区域和步长下未生成任何驻留点！');

        x_stay_vec = Xg(linear_idx);
        y_stay_vec = Yg(linear_idx);

        stay_grid.is_grid    = true;
        stay_grid.x_vec      = x_vec;
        stay_grid.y_vec      = y_vec;
        stay_grid.mask       = mask;
        stay_grid.linear_idx = linear_idx;
        stay_grid.step_x_mm  = stay_step_x_mm;
        stay_grid.step_y_mm  = stay_step_y_mm;
        stay_grid.grid_size  = size(Xg);

        nominal_step_mm = sqrt(stay_step_x_mm * stay_step_y_mm);

    case 'spiral'
        assert(stay_radius_mm > 0 && spiral_pitch_mm > 0 && spiral_arc_step_mm > 0, ...
            '螺旋参数必须 > 0');
        b = spiral_pitch_mm / (2 * pi); % r = b * theta
        theta_max = stay_radius_mm / b;

        % 通过数值弧长步进生成近似等弧长阿基米德螺旋点
        pts_x = center_xy_mm(1);
        pts_y = center_xy_mm(2);
        theta = 0.0;
        while theta < theta_max
            ds_dtheta = hypot(b, b * theta);
            dtheta = spiral_arc_step_mm / max(ds_dtheta, 1e-9);
            % 中点二阶修正
            theta_mid = theta + 0.5 * dtheta;
            dtheta = spiral_arc_step_mm / max(hypot(b, b * theta_mid), 1e-9);
            theta = theta + dtheta;
            if theta > theta_max
                break;
            end
            r_now = b * theta;
            pts_x(end + 1, 1) = center_xy_mm(1) + r_now * cos(theta); %#ok<SAGROW>
            pts_y(end + 1, 1) = center_xy_mm(2) + r_now * sin(theta); %#ok<SAGROW>
        end

        x_stay_vec = pts_x;
        y_stay_vec = pts_y;
        nominal_step_mm = sqrt(spiral_pitch_mm * spiral_arc_step_mm);

    otherwise
        error('不支持的 pattern_mode: %s（可选 ''grid'' 或 ''spiral''）', pattern_mode);
end

n_stay = numel(x_stay_vec);
r_max_actual = max(hypot(x_stay_vec - center_xy_mm(1), y_stay_vec - center_xy_mm(2)));

%% ========================== 3. 汇总信息与保存 .mat ==========================
stay_info = struct();
stay_info.pattern_mode        = lower(pattern_mode);
stay_info.region_shape        = lower(region_shape);
stay_info.center_xy_mm        = center_xy_mm;
stay_info.stay_radius_mm      = stay_radius_mm;
stay_info.max_actual_radius_mm = r_max_actual;
stay_info.workpiece_radius_mm = workpiece_radius_mm;
stay_info.num_points          = n_stay;
stay_info.nominal_step_mm     = nominal_step_mm;
stay_info.stay_step_x_mm      = stay_step_x_mm;
stay_info.stay_step_y_mm      = stay_step_y_mm;
stay_info.created_at          = datestr(now, 'yyyy-mm-dd HH:MM:SS');

fprintf('================== 驻留点生成汇总 ==================\n');
fprintf('  排布模式     : %s (%s)\n', stay_info.pattern_mode, stay_info.region_shape);
fprintf('  中心坐标     : (%.2f, %.2f) mm\n', center_xy_mm(1), center_xy_mm(2));
fprintf('  设定半径     : %.2f mm | 实际最大半径: %.2f mm (工件参考半径 %.2f mm)\n', ...
    stay_radius_mm, r_max_actual, workpiece_radius_mm);
if stay_grid.is_grid
    fprintf('  网格尺寸     : %d × %d | 步长: dx=%.3f mm, dy=%.3f mm\n', ...
        stay_grid.grid_size(1), stay_grid.grid_size(2), stay_step_x_mm, stay_step_y_mm);
else
    fprintf('  螺旋参数     : 螺距=%.3f mm, 弧长步长=%.3f mm\n', spiral_pitch_mm, spiral_arc_step_mm);
end
fprintf('  有效驻留点数 : %d\n', n_stay);
fprintf('====================================================\n');

if save_mat_file
    if ~isfolder(output_dir)
        mkdir(output_dir);
    end
    if isempty(output_prefix)
        r_str = strrep(sprintf('%.4g', stay_radius_mm), '.', 'p');
        s_str = strrep(sprintf('%.4g', nominal_step_mm), '.', 'p');
        output_prefix = sprintf('dwell_points_%s_R%smm_step%smm', ...
            stay_info.pattern_mode, r_str, s_str);
    end
    out_filepath = fullfile(output_dir, [output_prefix, '.mat']);
    save(out_filepath, 'x_stay_vec', 'y_stay_vec', 'stay_grid', 'stay_info');
    fprintf('已保存驻留点文件: %s\n', out_filepath);
end

%% ========================== 4. 可视化预览 ==========================
if show_plot
    figure('Name', '驻留点分布预览', 'Color', 'w', 'Position', [160, 120, 680, 620]);
    hold on; grid on; box on; axis equal;
    if strcmpi(pattern_mode, 'spiral')
        plot(x_stay_vec, y_stay_vec, '-', 'Color', [0.75 0.85 1.0], 'LineWidth', 0.8);
    end
    plot(x_stay_vec, y_stay_vec, 'b.', 'MarkerSize', 8, 'DisplayName', sprintf('驻留点 (N=%d)', n_stay));

    th = linspace(0, 2*pi, 361);
    if workpiece_radius_mm > 0
        plot(center_xy_mm(1) + workpiece_radius_mm * cos(th), ...
             center_xy_mm(2) + workpiece_radius_mm * sin(th), ...
             'r--', 'LineWidth', 1.6, 'DisplayName', sprintf('工件参考轮廓 R=%.1f mm', workpiece_radius_mm));
    end
    if strcmpi(region_shape, 'circle') || strcmpi(pattern_mode, 'spiral')
        plot(center_xy_mm(1) + stay_radius_mm * cos(th), ...
             center_xy_mm(2) + stay_radius_mm * sin(th), ...
             'k:', 'LineWidth', 1.4, 'DisplayName', sprintf('驻留区边界 R=%.1f mm', stay_radius_mm));
    end
    plot(center_xy_mm(1), center_xy_mm(2), 'k+', 'MarkerSize', 10, 'LineWidth', 1.6, 'HandleVisibility', 'off');
    hold off;

    lim = max(stay_radius_mm, workpiece_radius_mm) * 1.15;
    xlim([center_xy_mm(1) - lim, center_xy_mm(1) + lim]);
    ylim([center_xy_mm(2) - lim, center_xy_mm(2) + lim]);
    xlabel('X (mm)'); ylabel('Y (mm)');
    title(sprintf('驻留点分布 [%s | N=%d | 步长 %.2f mm | R=%.1f mm]', ...
        stay_info.pattern_mode, n_stay, nominal_step_mm, stay_radius_mm));
    legend('Location', 'best');
end
