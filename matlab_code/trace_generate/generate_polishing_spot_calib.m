%% generate_polishing_spot_calib.m
% 生成五自由度并联机器人“抛光斑标定”CTRL 混合轨迹文件 (.dat / 可选 .csv)
%
% 标定流程（严格对应控制器 CTRL 新增指令 32/33/40/41）：
%   1) TOOL_STOP(41)        : 防呆确认公转、自转电机均处于停止状态
%   2) [可选] MOVEABS(2)    : 移动到标定点上方起始位姿（也可从当前位姿直接开始）
%   3) FORCE_CFG(30)        : 启动法向力控段
%   4) FORCE_WAIT_READY(32) : 在公转、自转不转动的情况下接触工件，直至接触力稳定达到期望值
%   5) TOOL_START(40)       : 恒力闭环不中断的前提下开启公转和自转电机
%   6) FORCE_HOLD(33)       : 在同一位置以恒力维持指定时长（修改 hold_time_s 即可调整时间）
%   7) 停止电机、垂直离开工件表面，并最终回到安全位 (0, 0, -800)
%      - 方式 A (stop_tool_before_leave = true) : TOOL_STOP(41) -> FORCE_OFF(31) -> [可选垂直抬升] -> MOVEABS(0,0,-800)
%      - 方式 B (stop_tool_before_leave = false): FORCE_OFF(31) -> [可选垂直抬升] -> TOOL_STOP(41) -> MOVEABS(0,0,-800)
%
% 注意：
%   - 本文件必须通过上位机 Ctrl Trace (EVENT_CTRL) 下发执行，普通 Trace 不支持。
%   - 上位机 TraceProtocol 会在文件末尾自动附加 CMD_NONE(0)，此处无需手动写入。
%   - 单位：位置为微米(μm)，角度为角秒("，1°=3600")，转速为 rpm，时间为 ms。
%   - 二进制格式：无文件头，小端序单精度浮点 (float32)，每条指令固定 7 个 float。

clc; clear; close all;

%% 1. 核心标定参数（每次实验主要修改此区）
hold_time_s = 90;                % 启动电机后的恒力维持时间 (s)，精确到 1 ms
rev_rpm     = 150;               % 公转目标转速 (rpm)，正负号表方向，绝对值 <= 2000，0=不启动
rot_rpm     = 362.1;               % 自转目标转速 (rpm)，正负号表方向，绝对值 <= 2000，0=不启动

%% 2. 位置与离开方式配置
% true : 先 MOVEABS 到 start_pos/(phi_touch,theta_touch) 再下探接触
% false: 直接从当前点动到位姿开始下探（控制器通过 DPOS 捕获当前位姿）
use_abs_start = true;
ang_dir = 3*pi/3;
start_pos     = [2+15*cos(ang_dir), -8.5+15*sin(ang_dir), -875];    % 标定点上方起始位置 (mm)（use_abs_start=true 时有效）
phi_touch     = 0;               % 标定姿态 phi (°)
theta_touch   = 0;               % 标定姿态 theta (°)

% 离开工件与复位参数：
% 先沿 +Z 垂直抬升 z_up_mm 脱离工件表面（设为 0 则跳过，防偏心标定点斜向擦伤），
% 再通过 MOVEABS 回到最终安全位置 final_pos = [0, 0, -800]
z_up_mm       = 15;              % 先垂直抬升高度 (mm)，>= 0（0=直接回 final_pos）
final_pos     = [0, 0, -800];    % 流程结束后最终回到的位置 (mm)
phi_final     = 0;               % 最终姿态 phi (°)
theta_final   = 0;               % 最终姿态 theta (°)

%% 3. 力控与接触达标判据参数
force_mode            = 2;       % 1=接触搜索，2=恒力保持
force_target_N        = 5.0;     % 期望恒力值 (N)
force_contact_N       = 2.0;     % 接触判定阈值 (N)
force_ramp_step_N     = 0.001;   % 目标力斜坡步长 (N/ms)，必须 > 0
max_adjust_um         = 50000.0; % 最大搜索与修正行程限幅 (μm)

force_wait_tol_N      = 0.3;     % 接触力到达容差 |Fz - F_target| <= tol (N)
force_wait_settle_ms  = 300;     % 连续满足容差的稳定时长 (ms)
force_wait_timeout_ms = 30000;   % 接触与加载超时保护 (ms)

%% 4. 电机同步与离面顺序配置
% tool_wait_ready:
%   0 = 发启动指令握手完成(≤10ms)后立即进入 FORCE_HOLD 开始计时
%   1 = 保持恒力并等待公转实测转速与自转梯度加速均到位后，再进入 FORCE_HOLD 开始计时
tool_wait_ready        = 0;      % 0 或 1
tool_start_timeout_ms  = 10000;  % 启动等待超时 (ms)

% stop_tool_before_leave:
%   true : 恒力计时结束后先停电机，再 FORCE_OFF 并抬升离开（无甩液）
%   false: 恒力计时结束后先 FORCE_OFF 并抬升离开，到达安全高度后再停电机（离面时间边界最锐利）
stop_tool_before_leave = false;
% tool_wait_stop:
%   1 = 等待电机确认停转后再执行下一条指令
%   0 = 发出停转指令后立即执行下一条（配合 stop_tool_before_leave=true 可实现同步停转+抬升）
tool_wait_stop         = 1;      % 0 或 1
tool_stop_timeout_ms   = 5000;   % 停转等待超时 (ms)

%% 5. 输出文件选项
custom_filename = '';            % 留空则按参数自动命名；否则使用指定文件名（不含扩展名）
export_csv      = true;          % true 时在同目录额外导出可读 .csv 便于核对

%% 参数校验（与控制器端校验规则保持一致）
max_tool_rpm = 2000;
assert(hold_time_s > 0, '恒力维持时间 hold_time_s 必须大于 0');
hold_duration_ms = round(hold_time_s * 1000);
assert(abs(hold_duration_ms - hold_time_s * 1000) < 1e-6, ...
    'hold_time_s 必须精确到 1 ms (0.001 s) 整数倍');
assert(hold_duration_ms >= 1 && hold_duration_ms <= 16777216, ...
    'hold_duration_ms 超出 float32 精确整数范围 [1, 16777216]');

assert(abs(rev_rpm) <= max_tool_rpm && abs(rot_rpm) <= max_tool_rpm, ...
    '公转/自转转速绝对值不能超过 %d rpm', max_tool_rpm);
assert(rev_rpm ~= 0 || rot_rpm ~= 0, ...
    '公转与自转转速不能同时为 0');

assert(force_mode == 1 || force_mode == 2, 'force_mode 只能为 1 或 2');
assert(force_target_N >= 0, 'force_target_N 不能为负数');
assert(force_contact_N > 0, 'force_contact_N 必须大于 0');
assert(force_ramp_step_N > 0, 'force_ramp_step_N 必须大于 0');
assert(max_adjust_um > 0, 'max_adjust_um 必须大于 0');

assert(force_wait_tol_N > 0, 'force_wait_tol_N 必须大于 0');
assert(force_wait_settle_ms >= 1, 'force_wait_settle_ms 必须 >= 1');
assert(force_wait_timeout_ms >= force_wait_settle_ms, ...
    'force_wait_timeout_ms 必须 >= force_wait_settle_ms');

assert(tool_wait_ready == 0 || tool_wait_ready == 1, 'tool_wait_ready 只能为 0 或 1');
assert(tool_wait_stop == 0 || tool_wait_stop == 1, 'tool_wait_stop 只能为 0 或 1');
assert(tool_start_timeout_ms > 0 && tool_stop_timeout_ms > 0, '工具超时参数必须大于 0');

assert(z_up_mm >= 0, '垂直抬升高度 z_up_mm 不能为负数');

%% 构造 7xN 轨迹指令矩阵
% 指令列向量格式: [cmd; p1; p2; p3; p4; p5; p7]
cmds = zeros(7, 0);

% 1) 防呆：确保公转和自转电机均已停止并确认停转 (stop_mask=0 全停, wait_stop=1)
cmd_init_tool_stop = [41; 0; 1; tool_stop_timeout_ms; 0; 0; 0];
cmds(:, end + 1) = cmd_init_tool_stop;

% 2) [可选] 移动到标定点上方起始位姿
if use_abs_start
    cmd_start_pos = [2; start_pos(:) * 1e3; phi_touch * 3600; theta_touch * 3600; 0];
    cmds(:, end + 1) = cmd_start_pos;
end

% 3) FORCE_CFG: 进入力控段
cmd_force_cfg = [30; force_mode; force_target_N; force_contact_N; ...
    force_ramp_step_N; max_adjust_um; 0];
cmds(:, end + 1) = cmd_force_cfg;

% 4) FORCE_WAIT_READY: 停转接触工件，等待实际力稳定达到期望值
cmd_force_wait = [32; force_wait_tol_N; force_wait_settle_ms; ...
    force_wait_timeout_ms; 0; 0; 0];
cmds(:, end + 1) = cmd_force_wait;

% 5) TOOL_START: 开启公转与自转电机（恒力闭环持续维持）
cmd_tool_start = [40; rev_rpm; rot_rpm; tool_wait_ready; ...
    tool_start_timeout_ms; 0; 0];
cmds(:, end + 1) = cmd_tool_start;

% 6) FORCE_HOLD: 在同一位置以恒力维持指定时长
cmd_force_hold = [33; 0; 0; 0; 0; 0; hold_duration_ms];
cmds(:, end + 1) = cmd_force_hold;

% 7) 退出力控、停电机、垂直离面并回到最终安全位 (0, 0, -800)
cmd_force_off     = [31; zeros(6, 1)];
cmd_lift_z        = [1; 0; 0; z_up_mm * 1e3; 0; 0; 0];
cmd_end_tool_stop = [41; 0; tool_wait_stop; tool_stop_timeout_ms; 0; 0; 0];
cmd_return_final  = [2; final_pos(:) * 1e3; phi_final * 3600; theta_final * 3600; 0];

if stop_tool_before_leave
    cmds(:, end + 1) = cmd_end_tool_stop;
    cmds(:, end + 1) = cmd_force_off;
    if z_up_mm > 0
        cmds(:, end + 1) = cmd_lift_z;
    end
    cmds(:, end + 1) = cmd_return_final;
else
    cmds(:, end + 1) = cmd_force_off;
    if z_up_mm > 0
        cmds(:, end + 1) = cmd_lift_z;
    end
    cmds(:, end + 1) = cmd_end_tool_stop;
    cmds(:, end + 1) = cmd_return_final;
end

N_total = size(cmds, 2);

%% 写入 data 文件夹
script_dir = fileparts(mfilename('fullpath'));
output_dir = fullfile(script_dir, 'data');
if ~exist(output_dir, 'dir')
    mkdir(output_dir);
end

if isempty(custom_filename)
    base_name = sprintf('polishing_spot_calib_%gs_%gN_rev%g_rot%gpos%g_%g_%g', ...
        hold_time_s, force_target_N, rev_rpm, rot_rpm,start_pos(1),start_pos(2),start_pos(3));
    base_name = strrep(base_name, '.', 'p');
else
    base_name = custom_filename;
end

dat_path = fullfile(output_dir, [base_name, '.dat']);
fid = fopen(dat_path, 'wb');
if fid == -1
    error('无法创建文件: %s', dat_path);
end
fwrite(fid, cmds, 'single', 'l');  % single=float32，l=little-endian
fclose(fid);

if export_csv
    csv_path = fullfile(output_dir, [base_name, '.csv']);
    fid_csv = fopen(csv_path, 'w');
    if fid_csv == -1
        error('无法创建文件: %s', csv_path);
    end
    fprintf(fid_csv, 'cmd,x,y,z,phi,theta,ticks\n');
    fprintf(fid_csv, '%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', cmds);
    fclose(fid_csv);
end

%% 打印生成摘要与完整指令表
fprintf('=====================================================\n');
fprintf('抛光斑标定轨迹已生成:\n');
fprintf('  DAT: %s (%d 条记录, %d bytes)\n', dat_path, N_total, N_total * 7 * 4);
if export_csv
    fprintf('  CSV: %s\n', csv_path);
end
fprintf('核心参数:\n');
fprintf('  恒力目标: %.3f N (接触阈值 %.3f N, 斜坡 %.4f N/ms)\n', ...
    force_target_N, force_contact_N, force_ramp_step_N);
fprintf('  达标判据: ±%.3f N 持续 %d ms (超时 %d ms)\n', ...
    force_wait_tol_N, force_wait_settle_ms, force_wait_timeout_ms);
fprintf('  电机转速: 公转 %.1f rpm, 自转 %.1f rpm (wait_ready=%d)\n', ...
    rev_rpm, rot_rpm, tool_wait_ready);
fprintf('  维持时间: %.3f s (%d ms)\n', hold_time_s, hold_duration_ms);
if use_abs_start
    fprintf('  起始位姿: (%.2f, %.2f, %.2f) mm, phi=%.2f°, theta=%.2f°\n', ...
        start_pos, phi_touch, theta_touch);
else
    fprintf('  起始位姿: 当前 DPOS 位姿\n');
end
if stop_tool_before_leave
    fprintf('  离面顺序: 先停电机 (wait_stop=%d) -> FORCE_OFF -> +Z抬升%.1fmm -> MOVEABS(%.1f, %.1f, %.1f) mm\n', ...
        tool_wait_stop, z_up_mm, final_pos);
else
    fprintf('  离面顺序: 先 FORCE_OFF -> +Z抬升%.1fmm -> 停电机 (wait_stop=%d) -> MOVEABS(%.1f, %.1f, %.1f) mm\n', ...
        z_up_mm, tool_wait_stop, final_pos);
end
fprintf('指令明细:\n');
for k = 1:N_total
    fprintf('  [%2d] %-16s : [%g, %g, %g, %g, %g, %g, %g]\n', ...
        k, SpotCmdName(cmds(1, k)), cmds(:, k));
end
fprintf('=====================================================\n');

function name = SpotCmdName(cmd_id)
    switch cmd_id
        case 1,  name = 'MOVE';
        case 2,  name = 'MOVEABS';
        case 30, name = 'FORCE_CFG';
        case 31, name = 'FORCE_OFF';
        case 32, name = 'FORCE_WAIT_READY';
        case 33, name = 'FORCE_HOLD';
        case 40, name = 'TOOL_START';
        case 41, name = 'TOOL_STOP';
        otherwise, name = 'UNKNOWN';
    end
end
