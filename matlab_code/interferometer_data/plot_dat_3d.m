%% 读取指定 .dat 面形/抛光斑文件并进行光滑三维面形可视化
% 支持自动识别两类 .dat 文件：
%   1. surface_match_diff.m 导出的抛光斑二进制 .dat 文件（魔数 'SPOTDAT1'）
%   2. Zygo 激光干涉仪原始二进制 .dat 文件（魔数 0x881B036F）

clear; clc; close all;

%% ========================== 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end

% 指定要读取的 .dat 文件路径（留空 '' 时弹出文件选择框）
dat_file = '';
default_dir = fullfile(script_dir, 'data');

% 显示参数
downsample_step = 0;      % 降采样步长：0 = 自动（抛光斑不降采样，整幅干涉仪图自动降采样防卡顿）
use_lighting    = false;  % 是否叠加三维光照渲染（false 时色阶与 colorbar 严格对应）
override_px_per_mm = [];  % 仅对 Zygo 原始文件生效：留空 [] 读文件头，可填如 17.15 覆盖分辨率
remove_tilt_zygo   = true;% 仅对 Zygo 原始文件生效：是否去除一阶平面倾斜

%% ========================== 1. 选择并读取 .dat ==========================
if isempty(dat_file)
    start_dir = default_dir;
    if ~isfolder(start_dir), start_dir = script_dir; end
    [fn, fp] = uigetfile(fullfile(start_dir, '*.dat'), '选择要绘制的 .dat 文件');
    if isequal(fn, 0), disp('已取消选择。'); return; end
    dat_file = fullfile(fp, fn);
elseif ~isfile(dat_file)
    cand = fullfile(script_dir, dat_file);
    if isfile(cand)
        dat_file = cand;
    else
        error('找不到文件: %s', dat_file);
    end
end

[~, fname, fext] = fileparts(dat_file);
disp_name = [fname fext];

% 读取前 8 字节识别文件格式
fid = fopen(dat_file, 'r', 'ieee-be');
assert(fid > 0, '无法打开文件: %s', dat_file);
head8 = fread(fid, 8, 'uint8=>uint8')';
fclose(fid);

if strcmp(char(head8), 'SPOTDAT1')
    % --- 导出的抛光斑 .dat ---
    addpath(script_dir);
    [Z, x_mm, y_mm, meta] = loadSpotDat(dat_file);
    z_unit = meta.unit;
    file_type = '导出抛光斑 (.dat)';
    px_per_mm = meta.px_per_mm;
else
    magic_be = uint32(head8(1))*16777216 + uint32(head8(2))*65536 + uint32(head8(3))*256 + uint32(head8(4));
    assert(magic_be == hex2dec('881B036F'), ...
        '无法识别的 .dat 文件格式: %s', disp_name);
    % --- Zygo 原始干涉仪 .dat ---
    [Z, x_mm, y_mm, px_per_mm] = readZygoRawDat(dat_file, override_px_per_mm, remove_tilt_zygo);
    z_unit = 'nm';
    file_type = 'Zygo 原始面形 (.dat)';
end

[ny, nx] = size(Z);
valid_cnt = nnz(~isnan(Z));
fprintf('已读取 [%s]: %s\n', file_type, disp_name);
fprintf('  矩阵尺寸: %d × %d | 有效点数: %d | 分辨率: %.2f px/mm | Z范围: [%.1f, %.1f] %s\n', ...
    ny, nx, valid_cnt, px_per_mm, min(Z(:), [], 'omitnan'), max(Z(:), [], 'omitnan'), z_unit);

%% ========================== 2. 降采样准备与光滑三维面形绘图 ==========================
if downsample_step <= 0
    % 控制网格规模在 ~20 万节点以内，兼顾面形细节与交互旋转流畅度
    if numel(Z) > 200000
        step = max(2, ceil(sqrt(numel(Z) / 200000)));
    else
        step = 1;
    end
else
    step = downsample_step;
end

[X, Y] = meshgrid(x_mm(1:step:end), y_mm(1:step:end));
Zs = Z(1:step:end, 1:step:end);

% 自适应 1080p 屏幕尺寸（确保标题栏完全可见可拖动）
scr = get(0, 'ScreenSize');
w = min(920, round(scr(3) * 0.72));
h = min(600, scr(4) - 160);
pos = [round((scr(3) - w)/2), max(55, round((scr(4) - h - 90)/2)), w, h];

fig = figure('Name', sprintf('三维光滑面形预览: %s', disp_name), ...
    'Position', pos, 'Color', 'w');

surf(X, Y, Zs, 'EdgeColor', 'none', 'FaceColor', 'interp');
shading interp;
colormap(jet);
cb = colorbar;
ylabel(cb, sprintf('高度 Z (%s)', z_unit));

if use_lighting
    camlight('headlight');
    lighting gouraud;
    material dull;
end

grid on;
box on;
xlabel('X (mm)');
ylabel('Y (mm)');
zlabel(sprintf('Z (%s)', z_unit));
title(sprintf('%s  [%s | %.2f px/mm | 步长=%d]', ...
    disp_name, file_type, px_per_mm, step), 'Interpreter', 'none');
view(-35, 35);
axis tight;
% 保持 X、Y 物理刻度严格 1:1 等比例，Z 轴按合理视觉高度自适应缩放
xy_span = max(x_mm(end) - x_mm(1), y_mm(end) - y_mm(1));
z_span  = max(Zs(:), [], 'omitnan') - min(Zs(:), [], 'omitnan');
if xy_span > 0 && z_span > 0
    daspect([1, 1, (z_span / xy_span) * 1.8]);
end

%% ========================== 本地辅助函数 ==========================
function [Z, x_mm, y_mm, px_per_mm] = readZygoRawDat(filepath, override_px_per_mm, do_detrend)
    fid = fopen(filepath, 'r', 'ieee-be');
    cleanupObj = onCleanup(@() fclose(fid));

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
    if phase_res == 0, pr = 4096; elseif phase_res == 1, pr = 32768; else, pr = 131072; end
    sf = 1; if data_sign == 1, sf = -1; end

    Z_full = nan(size(phase));
    Z_full(valid) = double(phase(valid)) * sf * isf * obl * wl / pr * 1e9;

    % 裁剪到有效数据外接框
    [ys, xs] = find(valid);
    r1 = min(ys); r2 = max(ys);
    c1 = min(xs); c2 = max(xs);
    Z = flipud(Z_full(r1:r2, c1:c2));

    if ~isempty(override_px_per_mm) && override_px_per_mm > 0
        px_per_mm = double(override_px_per_mm);
        px_mm = 1 / px_per_mm;
    else
        px_mm = double(camres) * 1e3;
        px_per_mm = 1 / px_mm;
    end

    [ny, nx] = size(Z);
    x_mm = ((0:(nx-1)) - (nx-1)/2) * px_mm;
    y_mm = ((0:(ny-1)) - (ny-1)/2) * px_mm;

    if do_detrend
        [Xg, Yg] = meshgrid(x_mm, y_mm);
        v = ~isnan(Z);
        A = [Xg(v), Yg(v), ones(nnz(v), 1)];
        Z(v) = Z(v) - A * (A \ Z(v));
    end
end
