%% dat_to_csv.m
% 将五自由度并联机器人轨迹二进制文件 (.dat) 转换为文本表格 (.csv)
%
% .dat 格式说明：
%   - 无文件头，小端序单精度浮点 (float32 / single)
%   - 每条记录固定 7 个 float (28 bytes)：
%       普通运动指令: [cmd, x_um, y_um, z_um, phi_arcsec, theta_arcsec, ticks]
%       FORCE_CFG(30):        [30, mode, target_N, contact_N, ramp_step_N, max_adjust_um, reserved]
%       FORCE_OFF(31):        [31, 0, 0, 0, 0, 0, 0]
%       FORCE_WAIT_READY(32): [32, force_tol_N, settle_ms, timeout_ms, 0, 0, 0]
%       FORCE_HOLD(33):       [33, 0, 0, 0, 0, 0, duration_ms]
%       TOOL_START(40):       [40, rev_rpm, rot_rpm, wait_ready, timeout_ms, 0, 0]
%       TOOL_STOP(41):        [41, stop_mask, wait_stop, timeout_ms, 0, 0, 0]
%       CMD_NONE(0):          [0,  0, 0, 0, 0, 0, 0]
%   - 单位：x,y,z 为微米(μm)；phi,theta 为角秒(")，1°=3600"
%
% 使用方法：
%   1) 直接运行：dat_file 留空时弹出文件选择框（默认定位到 data/ 目录）
%   2) 指定路径：将 dat_file 设为目标 .dat 文件路径；csv_file 留空则自动输出到同目录同名 .csv

clc; clear;

%% 参数设置
script_dir = fileparts(mfilename('fullpath'));
default_data_dir = fullfile(script_dir, 'data');

dat_file = '';  % 留空则弹窗选择；也可直接填写路径，如 fullfile(default_data_dir, 'force_control_hold_30s.dat')
csv_file = '';  % 留空则自动生成与 .dat 同目录、同名的 .csv 文件

%% 选择或校验输入文件
if isempty(dat_file)
    if ~exist(default_data_dir, 'dir')
        default_data_dir = script_dir;
    end
    [fname, fpath] = uigetfile( ...
        {'*.dat', '轨迹二进制文件 (*.dat)'; '*.*', '所有文件 (*.*)'}, ...
        '选择待转换的 .dat 轨迹文件', default_data_dir);
    if isequal(fname, 0)
        fprintf('已取消转换。\n');
        return;
    end
    dat_file = fullfile(fpath, fname);
end

if ~exist(dat_file, 'file')
    error('找不到输入文件: %s', dat_file);
end

if isempty(csv_file)
    [fpath, fname, ~] = fileparts(dat_file);
    csv_file = fullfile(fpath, [fname, '.csv']);
end

%% 读取 .dat 二进制数据
file_info = dir(dat_file);
bytes_per_record = 7 * 4;
if file_info.bytes == 0
    error('输入文件为空: %s', dat_file);
end
if mod(file_info.bytes, bytes_per_record) ~= 0
    warning('文件字节数 (%d) 不是 %d 的整数倍，末尾不完整字节将被忽略。', ...
        file_info.bytes, bytes_per_record);
end

fid_in = fopen(dat_file, 'rb');
if fid_in == -1
    error('无法打开输入文件: %s', dat_file);
end
raw = fread(fid_in, inf, 'single=>double', 0, 'l');  % 小端序 float32
fclose(fid_in);

N_records = floor(numel(raw) / 7);
data = reshape(raw(1 : N_records * 7), 7, N_records);  % 7 x N

%% 写入 .csv 文件
[out_dir, ~, ~] = fileparts(csv_file);
if ~isempty(out_dir) && ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

fid_out = fopen(csv_file, 'w');
if fid_out == -1
    error('无法创建输出文件: %s', csv_file);
end

% 列顺序与控制器 TABLE 协议一致：第 5 列为 phi(轴9)，第 6 列为 theta(轴10)
fprintf(fid_out, 'cmd,x,y,z,phi,theta,ticks\n');
fprintf(fid_out, '%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', data);
fclose(fid_out);

%% 输出转换摘要
fprintf('转换完成！\n');
fprintf('输入文件: %s\n', dat_file);
fprintf('输出文件: %s\n', csv_file);
fprintf('总记录数: %d（原始大小: %.2f KB）\n', N_records, file_info.bytes / 1024);

% 统计各类指令数量
cmds = data(1, :);
unique_cmds = unique(cmds);
fprintf('指令分布:\n');
for k = 1:numel(unique_cmds)
    c = unique_cmds(k);
    cnt = sum(cmds == c);
    fprintf('  cmd=%-3g (%s): %d 条\n', c, CmdName(c), cnt);
end

% 统计普通运动指令的位姿范围，便于快速核对单位（um / 角秒）
motion_mask = ismember(cmds, [1, 2, 9, 10]);
if any(motion_mask)
    phi_vals   = data(5, motion_mask);
    theta_vals = data(6, motion_mask);
    fprintf('运动指令姿态范围:\n');
    fprintf('  phi:   [%.3f, %.3f] 角秒 ([%.4f, %.4f] deg)\n', ...
        min(phi_vals), max(phi_vals), min(phi_vals) / 3600, max(phi_vals) / 3600);
    fprintf('  theta: [%.3f, %.3f] 角秒 ([%.4f, %.4f] deg)\n', ...
        min(theta_vals), max(theta_vals), min(theta_vals) / 3600, max(theta_vals) / 3600);
end

%% 辅助函数：指令代号说明
function name = CmdName(cmd_id)
    switch cmd_id
        case 0,  name = 'CMD_NONE';
        case 1,  name = 'MOVE';
        case 2,  name = 'MOVEABS';
        case 9,  name = 'MOVE_PT';
        case 10, name = 'MOVE_PTABS';
        case 20, name = 'MOVE_DELAY';
        case 30, name = 'FORCE_CFG';
        case 31, name = 'FORCE_OFF';
        case 32, name = 'FORCE_WAIT_READY';
        case 33, name = 'FORCE_HOLD';
        case 40, name = 'TOOL_START';
        case 41, name = 'TOOL_STOP';
        otherwise, name = 'UNKNOWN';
    end
end
