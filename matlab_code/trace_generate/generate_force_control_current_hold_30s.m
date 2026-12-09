%% generate_force_control_current_hold_30s.m
% 生成五自由度并联机器人力控算法测试轨迹二进制文件
% 轨迹顺序：
%   1) FORCE_CFG 启动力控，控制器记录开启前的当前位置
%   2) 连续 30 s 将理论位置保持为该当前位置
%   3) FORCE_OFF 结束力控
%   4) MOVE 沿 Z 轴正方向相对移动 5 mm
%
% 实现原理：
%   控制器进入力控时使用 DPOS 初始化 nominal_pos；随后发送零增量 MOVE_PT，
%   使理论位置始终保持为力控开启前捕获的当前位置，无需在文件中写死坐标。
%
% 注意：本文件必须通过 CTRL 混合轨迹执行，普通 TRAJ 不接受 FORCE_CFG/FORCE_OFF。
% 单位：位置输出为微米(μm)，角度输出为角秒(")，1°=3600"
% 数据格式：小端序单精度浮点，每组 7 个 float [cmd, p1, p2, p3, p4, p5, p7]

clc; clear; close all;

%% 时间与退出运动参数
hold_time  = 30;                 % 力控保持时间 (s)
dt         = 1e-3;               % PT 指令周期 (s)
z_up_mm    = 5;                  % 力控结束后沿 +Z 的相对位移 (mm)

%% 力控参数（上机前请根据传感器标定和试验要求确认）
force_mode        = 2;           % 1=接触搜索，2=恒力保持
force_target_N    = 5;           % 目标力 (N)
force_contact_N   = 2;           % 接触判定阈值及接触前参考力 (N)
force_ramp_step_N = 0.001;       % 每控制周期的目标力变化量 (N/周期)
max_adjust_um     = 50000.0;     % 本次轨迹允许的最大 Z 修正量 (μm)

%% 参数校验
assert(hold_time > 0 && dt > 0, '保持时间和指令周期必须大于 0');
assert(z_up_mm > 0, 'Z 轴正方向位移必须大于 0');
assert(force_mode == 1 || force_mode == 2, '力控模式只能为 1 或 2');
assert(force_target_N >= 0, '目标力不能为负数');
assert(force_contact_N > 0, '接触判定阈值必须大于 0');
assert(force_ramp_step_N > 0, '每周期的目标力变化量必须大于 0');
assert(max_adjust_um > 0, '最大 Z 修正量必须大于 0');

N_hold = round(hold_time / dt);
assert(abs(N_hold * dt - hold_time) < 1e-9, ...
    '保持时间必须是指令周期的整数倍');

%% 构造轨迹指令
% 1) FORCE_CFG = [30, mode, target_N, contact_N, ramp_step_N, max_adjust_um, reserved]
%    控制器等待已有普通运动结束后读取 DPOS，作为本次力控的理论位置基准。
force_cfg_cmd = [30; force_mode; force_target_N; force_contact_N; ...
    force_ramp_step_N; max_adjust_um; 0];

% 2) 零增量 MOVE_PT = [9, 0, 0, 0, 0, 0, ticks]
%    每条 ticks=1，重复 N_hold 次对应 30 s 的名义理论位置流。
%    控制器每拍输出 nominal_pos + adj_pos，因此实际位置允许由力控算法调整。
hold_cmd_template = [9; zeros(5, 1); 1];
hold_cmds = repmat(hold_cmd_template, 1, N_hold);

% 3) 结束力控，控制器等待当前带修正量的运动完成后再恢复普通段
force_off_cmd = [31; zeros(6, 1)];

% 4) 普通段相对运动：X/Y 不变，Z 增加 5 mm，姿态增量为 0
%    MOVE 不使用第 7 字段，因此设为 0。
z_up_cmd = [1; 0; 0; z_up_mm * 1e3; 0; 0; 0];

data = [force_cfg_cmd, hold_cmds, force_off_cmd, z_up_cmd];
N_total = size(data, 2);

%% 写入 data 文件夹
script_dir = fileparts(mfilename('fullpath'));
output_dir = fullfile(script_dir, 'data');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end
filename = fullfile(output_dir, 'force_control_current_hold_30s.dat');

fid = fopen(filename, 'wb');
if fid == -1
    error('无法创建文件: %s', filename);
end
fwrite(fid, data, 'single', 'l');  % single=float32，l=little-endian
fclose(fid);

fprintf('轨迹文件已生成: %s\n', filename);
fprintf('总记录数: %d（零增量保持点: %d）\n', N_total, N_hold);
fprintf('力控模式: %d，目标力: %.3f N，保持时间: %.1f s\n', ...
    force_mode, force_target_N, N_hold * dt);
fprintf('理论位置: 力控开启前的当前位置（由控制器通过 DPOS 捕获）\n');
fprintf('结束力控后沿 +Z 相对移动: %.3f mm\n', z_up_mm);
fprintf('文件大小: %.2f KB（%d bytes）\n', ...
    N_total * 7 * 4 / 1024, N_total * 7 * 4);
