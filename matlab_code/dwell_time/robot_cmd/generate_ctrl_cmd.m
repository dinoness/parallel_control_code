%% 机器人 CTRL 混合轨迹指令文件生成脚本（脚本 4）
% 流程（B 方案 - 脚本 4）：
%   读取 velocity_planning/ 下脚本 3 输出的等时间间隔速度规划结果 (.mat)，
%   结合工件中心坐标、对刀起始高度 z_approach、恒力控与电机参数，生成上位机
%   Ctrl Trace (EVENT_CTRL) 可直接流式下发的二进制 .dat 指令文件与 1 s 抽样预览 .csv。
%
% 完整 CTRL 指令顺序（参考 generate_polishing_spot_calib.m 与 ctrl_mgr.bas）：
%   1) TOOL_STOP(41)        : 防呆确认公转、自转电机均已停止
%   2) 两段趋近 MOVEABS(2)  : 先水平到位至 (x_start, y_start, z_safe = z_approach + 20mm)，
%                             再垂直下降至对刀起始高度 (x_start, y_start, z_approach)
%   3) FORCE_CFG(30)        : 启动法向力控段（控制器锁定当前 DPOS 作为 nominal_pos）
%   4) FORCE_WAIT_READY(32) : 停转状态下探接触工件，直至接触力稳态达到目标值
%   5) TOOL_START(40)       : 恒力闭环下启动公转、自转电机（默认 wait_ready=1 等待稳速）
%   6) [条件] FORCE_HOLD(33): 若速度规划采用 'hold' 模式且 start_hold_s > 0，执行起点原地停留
%   7) M 条 MOVE_PTABS(10)  : 1 kHz (ticks=1) 绝对位姿连续扫描，Z 严格恒等于 z_approach_mm
%   8) [条件] FORCE_HOLD(33): 若 end_hold_s > 0，执行终点原地停留
%   9) 退出力控、停电机、垂直抬升离面并回到最终安全位 final_pos_mm
%      - stop_tool_before_leave = true : TOOL_STOP -> FORCE_OFF -> +Z 抬升 -> MOVEABS(final_pos)
%      - stop_tool_before_leave = false: FORCE_OFF -> +Z 抬升 -> TOOL_STOP -> MOVEABS(final_pos)
%
% 注意：
%   - 本文件必须通过上位机 Ctrl Trace (EVENT_CTRL) 下发执行，普通 Trace 不支持。
%   - 上位机 TraceProtocol 会在文件末尾自动附加 CMD_NONE(0)，此处不写入结束记录。
%   - 单位：位置为微米(μm)，角度为角秒("，1°=3600")，转速为 rpm，时间为 ms。
%   - 二进制格式：无文件头，小端序单精度浮点 (float32)，每条指令固定 7 个 float。

clear; clc; close all;

%% ========================== 1. 用户参数配置区 ==========================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir)
    script_dir = pwd;
end
parent_dir = fileparts(script_dir);

% --- 1) 输入文件（velocity_planning/*.mat，留空 '' 时弹出选择框） ---
vel_plan_file = '';

% --- 2) 工件坐标系与对刀接口（每次装夹/对刀主要修改此区） ---
workpiece_center_xy_mm = [2.0, -8.5];     % 工件中心在机器人坐标系下的 XY 坐标 (mm)
z_approach_mm          = -875.0;          % 对刀确定的接触搜索起始高度 (mm)（全程 MOVE_PTABS 名义 Z 严格等于此值）
z_safe_offset_mm       = 20.0;            % 两段趋近安全高度偏置 (mm)：z_safe = z_approach + 20 mm（+Z 向上）
workpiece_yaw_deg      = 0.0;             % 工件坐标系相对机器人 XY 的装夹偏航角 (°)，默认 0

phi_deg                = 0.0;             % 抛光姿态角 phi (°)
theta_deg              = 0.0;             % 抛光姿态角 theta (°)

% 离面与复位参数
z_up_mm                = 15.0;            % 结束加工后沿 +Z 垂直抬升高度 (mm)，>= 0
final_pos_mm           = [0.0, 0.0, -800.0]; % 流程结束后最终回到的安全位 (mm)
phi_final_deg          = 0.0;             % 最终姿态 phi (°)
theta_final_deg        = 0.0;             % 最终姿态 theta (°)

% --- 3) 工具转速与同步配置 ---
rev_rpm                = 150.0;           % 公转目标转速 (rpm)，正负表方向，|rpm| <= 2000，0=不启动
rot_rpm                = 362.1;           % 自转目标转速 (rpm)，正负表方向，|rpm| <= 2000，0=不启动
tool_wait_ready        = 1;               % 默认 1：保持恒力等待公转与自转稳速到位后再开始扫描
tool_start_timeout_ms  = 10000;           % 电机启动稳速等待超时 (ms)

stop_tool_before_leave = false;           % false=先 FORCE_OFF 并抬升再停电机；true=先停电机再抬升
tool_wait_stop         = 1;               % 1=等待停转确认；0=发出停转即继续
tool_stop_timeout_ms   = 5000;            % 电机停转等待超时 (ms)

% --- 4) 力控与接触达标判据参数 ---
force_mode             = 2;               % 1=接触搜索，2=恒力保持
force_target_N         = 5.0;             % 期望恒力值 (N)
force_contact_N        = 2.0;             % 接触判定阈值 (N)
force_ramp_step_N      = 0.001;           % 目标力斜坡步长 (N/ms)，必须 > 0
max_adjust_um          = 50000.0;         % 最大搜索与修正行程限幅 (μm)

force_wait_tol_N       = 0.3;             % 接触力达标容差 |Fz - F_target| <= tol (N)
force_wait_settle_ms   = 300;             % 连续满足容差的稳定时长 (ms)
force_wait_timeout_ms  = 30000;           % 接触与加载超时保护 (ms)

% --- 5) 安全工作空间软限位校验（写 .dat 前强制检查） ---
enable_workspace_check = true;
robot_x_lim_mm         = [-60.0, 60.0];   % 允许的机器人末端 X 范围 (mm)
robot_y_lim_mm         = [-60.0, 60.0];   % 允许的机器人末端 Y 范围 (mm)
robot_z_lim_mm         = [-920.0, -700.0];% 允许的机器人末端 Z 范围 (mm)
max_step_1ms_mm        = 0.025;           % 允许的 1 ms 最大单步 XY 位移 (mm)，对应 25 mm/s

% --- 6) 输出文件与预览选项 ---
output_dir             = script_dir;      % 默认输出到 matlab_code/dwell_time/robot_cmd/
custom_filename        = '';              % 留空则自动按输入文件与中心/高度/工艺参数命名（不含扩展名）
csv_export_mode        = 'preview';       % 仅支持 'preview'（全部控制指令 + 每 1 s 抽样）或 'none'
preview_interval_s     = 1.0;             % 'preview' 模式下 MOVE_PTABS 抽样间隔 (s)，默认 1 s
show_plot              = true;            % 是否绘制机器人坐标系轨迹与 3D 进退刀预览图

%% ========================== 2. 参数合法性校验 ==========================
t_all_start = tic;

assert(numel(workpiece_center_xy_mm) == 2 && all(isfinite(workpiece_center_xy_mm)), ...
    'workpiece_center_xy_mm 必须为 2 元有限向量 [xc, yc]');
assert(isscalar(z_approach_mm) && isfinite(z_approach_mm), 'z_approach_mm 必须为有限标量');
assert(isscalar(z_safe_offset_mm) && z_safe_offset_mm > 0, 'z_safe_offset_mm 必须 > 0');
assert(isscalar(workpiece_yaw_deg) && isfinite(workpiece_yaw_deg), 'workpiece_yaw_deg 必须为有限标量');
assert(isscalar(z_up_mm) && z_up_mm >= 0, 'z_up_mm 不能为负数');
assert(numel(final_pos_mm) == 3 && all(isfinite(final_pos_mm)), 'final_pos_mm 必须为 3 元有限向量');

max_tool_rpm = 2000;
assert(abs(rev_rpm) <= max_tool_rpm && abs(rot_rpm) <= max_tool_rpm, ...
    '公转/自转转速绝对值不能超过 %d rpm', max_tool_rpm);
assert(rev_rpm ~= 0 || rot_rpm ~= 0, '公转与自转转速不能同时为 0');
assert(tool_wait_ready == 0 || tool_wait_ready == 1, 'tool_wait_ready 只能为 0 或 1');
assert(tool_wait_stop == 0 || tool_wait_stop == 1, 'tool_wait_stop 只能为 0 或 1');
assert(tool_start_timeout_ms > 0 && tool_stop_timeout_ms > 0, '工具超时参数必须 > 0');

assert(force_mode == 1 || force_mode == 2, 'force_mode 只能为 1 或 2');
assert(force_target_N >= 0, 'force_target_N 不能为负数');
assert(force_contact_N > 0, 'force_contact_N 必须 > 0');
assert(force_ramp_step_N > 0, 'force_ramp_step_N 必须 > 0');
assert(max_adjust_um > 0, 'max_adjust_um 必须 > 0');
assert(force_wait_tol_N > 0, 'force_wait_tol_N 必须 > 0');
assert(force_wait_settle_ms >= 1, 'force_wait_settle_ms 必须 >= 1');
assert(force_wait_timeout_ms >= force_wait_settle_ms, ...
    'force_wait_timeout_ms 必须 >= force_wait_settle_ms');

assert(any(strcmpi(csv_export_mode, {'preview', 'none'})), ...
    'csv_export_mode 仅支持 ''preview'' 或 ''none''');
assert(isscalar(preview_interval_s) && preview_interval_s > 0, 'preview_interval_s 必须 > 0');

z_safe_mm = z_approach_mm + z_safe_offset_mm;

%% ========================== 3. 加载速度规划结果并做坐标变换 ==========================
vel_path = resolveInputPath(vel_plan_file, ...
    {fullfile(parent_dir, 'velocity_planning'), script_dir, parent_dir}, ...
    '选择 velocity_planning 输出的速度规划 .mat 文件');
S_vel = load(vel_path);

assert(isfield(S_vel, 'dt_s') && isfield(S_vel, 'start_xy_mm') && ...
       isfield(S_vel, 'x_mm') && isfield(S_vel, 'y_mm'), ...
    '输入 .mat 缺少 dt_s / start_xy_mm / x_mm / y_mm 字段');

dt_s = double(S_vel.dt_s);
assert(abs(dt_s - 0.001) < 1e-9, ...
    '力控段 MOVE_PTABS 要求采样间隔严格为 1 ms (0.001 s)，当前文件 dt_s = %.6g s！', dt_s);

start_xy_local = double(S_vel.start_xy_mm(:).');
x_local_mm     = double(S_vel.x_mm(:));
y_local_mm     = double(S_vel.y_mm(:));
M_ptabs        = numel(x_local_mm);
assert(M_ptabs >= 1 && numel(y_local_mm) == M_ptabs, 'x_mm 与 y_mm 长度不一致或为空');

% 读取可选起止原地停留时长（脚本 3 为 'hold' 模式时非零）
start_hold_ms = 0;
end_hold_ms   = 0;
if isfield(S_vel, 'plan_info')
    if isfield(S_vel.plan_info, 'start_hold_s') && S_vel.plan_info.start_hold_s > 0
        start_hold_ms = round(S_vel.plan_info.start_hold_s * 1000.0);
        assert(start_hold_ms >= 1 && start_hold_ms <= 16777216, ...
            'start_hold_ms (%d) 超出 float32 精确整数范围', start_hold_ms);
    end
    if isfield(S_vel.plan_info, 'end_hold_s') && S_vel.plan_info.end_hold_s > 0
        end_hold_ms = round(S_vel.plan_info.end_hold_s * 1000.0);
        assert(end_hold_ms >= 1 && end_hold_ms <= 16777216, ...
            'end_hold_ms (%d) 超出 float32 精确整数范围', end_hold_ms);
    end
end

% 工件局部坐标 -> 机器人基坐标系（支持可选装夹偏航角 workpiece_yaw_deg + 平移 workpiece_center_xy_mm）
xc = double(workpiece_center_xy_mm(1));
yc = double(workpiece_center_xy_mm(2));
if abs(workpiece_yaw_deg) > 1e-12
    yaw_rad = deg2rad(workpiece_yaw_deg);
    c_y = cos(yaw_rad);
    s_y = sin(yaw_rad);
    start_x_robot = xc + c_y * start_xy_local(1) - s_y * start_xy_local(2);
    start_y_robot = yc + s_y * start_xy_local(1) + c_y * start_xy_local(2);
    x_robot_mm    = xc + c_y * x_local_mm - s_y * y_local_mm;
    y_robot_mm    = yc + s_y * x_local_mm + c_y * y_local_mm;
else
    start_x_robot = xc + start_xy_local(1);
    start_y_robot = yc + start_xy_local(2);
    x_robot_mm    = xc + x_local_mm;
    y_robot_mm    = yc + y_local_mm;
end

%% ========================== 4. 安全工作空间与连续性硬校验 ==========================
x_min_r = min([start_x_robot; x_robot_mm; final_pos_mm(1)]);
x_max_r = max([start_x_robot; x_robot_mm; final_pos_mm(1)]);
y_min_r = min([start_y_robot; y_robot_mm; final_pos_mm(2)]);
y_max_r = max([start_y_robot; y_robot_mm; final_pos_mm(2)]);
z_min_r = min([z_approach_mm, z_safe_mm, z_approach_mm + z_up_mm, final_pos_mm(3)]);
z_max_r = max([z_approach_mm, z_safe_mm, z_approach_mm + z_up_mm, final_pos_mm(3)]);

% 校验相邻 1 ms 单步位移（包含 start_xy -> 第 1 条 MOVE_PTABS 的衔接）
dx_1ms = diff([start_x_robot; x_robot_mm]);
dy_1ms = diff([start_y_robot; y_robot_mm]);
max_step_actual_mm = max(hypot(dx_1ms, dy_1ms));
first_step_mm      = hypot(x_robot_mm(1) - start_x_robot, y_robot_mm(1) - start_y_robot);

if enable_workspace_check
    assert(x_min_r >= robot_x_lim_mm(1) - 1e-9 && x_max_r <= robot_x_lim_mm(2) + 1e-9, ...
        '轨迹 X 范围 [%.3f, %.3f] mm 超出安全限位 [%.1f, %.1f] mm！', ...
        x_min_r, x_max_r, robot_x_lim_mm(1), robot_x_lim_mm(2));
    assert(y_min_r >= robot_y_lim_mm(1) - 1e-9 && y_max_r <= robot_y_lim_mm(2) + 1e-9, ...
        '轨迹 Y 范围 [%.3f, %.3f] mm 超出安全限位 [%.1f, %.1f] mm！', ...
        y_min_r, y_max_r, robot_y_lim_mm(1), robot_y_lim_mm(2));
    assert(z_min_r >= robot_z_lim_mm(1) - 1e-9 && z_max_r <= robot_z_lim_mm(2) + 1e-9, ...
        '轨迹 Z 范围 [%.3f, %.3f] mm 超出安全限位 [%.1f, %.1f] mm！', ...
        z_min_r, z_max_r, robot_z_lim_mm(1), robot_z_lim_mm(2));
    assert(max_step_actual_mm <= max_step_1ms_mm + 1e-9, ...
        '检测到 1 ms 单步 XY 位移超限：%.6f mm (等效 %.2f mm/s) > 上限 %.6f mm！', ...
        max_step_actual_mm, max_step_actual_mm / dt_s, max_step_1ms_mm);
end

%% ========================== 5. 构造头尾控制指令与 1 kHz MOVE_PTABS 矩阵 ==========================
phi_arcsec         = phi_deg * 3600.0;
theta_arcsec       = theta_deg * 3600.0;
phi_final_arcsec   = phi_final_deg * 3600.0;
theta_final_arcsec = theta_final_deg * 3600.0;
z_approach_um      = z_approach_mm * 1e3;
z_safe_um          = z_safe_mm * 1e3;

% --- 5.1 头部控制指令 (7 × N_head) ---
head_cmds = zeros(7, 0);

% 1) 防呆：确认公转、自转均已停转
head_cmds(:, end + 1) = [41; 0; 1; tool_stop_timeout_ms; 0; 0; 0];

% 2) 两段安全趋近：先水平移动至 (x_start, y_start, z_safe)，再垂直下降至 (x_start, y_start, z_approach)
head_cmds(:, end + 1) = [2; start_x_robot * 1e3; start_y_robot * 1e3; z_safe_um; ...
    phi_arcsec; theta_arcsec; 0];
head_cmds(:, end + 1) = [2; start_x_robot * 1e3; start_y_robot * 1e3; z_approach_um; ...
    phi_arcsec; theta_arcsec; 0];

% 3) FORCE_CFG：进入力控段（控制器锁定当前 DPOS，即 nominal_pos(2) = z_approach_um）
head_cmds(:, end + 1) = [30; force_mode; force_target_N; force_contact_N; ...
    force_ramp_step_N; max_adjust_um; 0];

% 4) FORCE_WAIT_READY：停转接触工件并等待接触力稳态达标
head_cmds(:, end + 1) = [32; force_wait_tol_N; force_wait_settle_ms; ...
    force_wait_timeout_ms; 0; 0; 0];

% 5) TOOL_START：恒力闭环下启动公转与自转电机（默认 wait_ready=1 等待稳速到位）
head_cmds(:, end + 1) = [40; rev_rpm; rot_rpm; tool_wait_ready; ...
    tool_start_timeout_ms; 0; 0];

% 6) [条件] 起点原地恒力停留
if start_hold_ms > 0
    head_cmds(:, end + 1) = [33; 0; 0; 0; 0; 0; start_hold_ms];
end

% --- 5.2 核心扫描段：M 条 1 kHz MOVE_PTABS (7 × M, single 节省内存) ---
ptabs_cmds = zeros(7, M_ptabs, 'single');
ptabs_cmds(1, :) = single(10);                     % CMD_MOVE_PTABS = 10
ptabs_cmds(2, :) = single(x_robot_mm.' * 1e3);     % x (μm)
ptabs_cmds(3, :) = single(y_robot_mm.' * 1e3);     % y (μm)
ptabs_cmds(4, :) = single(z_approach_um);          % z 严格恒等于 z_approach_um
ptabs_cmds(5, :) = single(phi_arcsec);             % phi (角秒)
ptabs_cmds(6, :) = single(theta_arcsec);           % theta (角秒)
ptabs_cmds(7, :) = single(1);                      % ticks = 1 (1 ms)

% --- 5.3 尾部离面与复位控制指令 (7 × N_tail) ---
tail_cmds = zeros(7, 0);

% 8) [条件] 终点原地恒力停留
if end_hold_ms > 0
    tail_cmds(:, end + 1) = [33; 0; 0; 0; 0; 0; end_hold_ms];
end

cmd_force_off     = [31; zeros(6, 1)];
cmd_lift_z        = [1; 0; 0; z_up_mm * 1e3; 0; 0; 0];
cmd_end_tool_stop = [41; 0; tool_wait_stop; tool_stop_timeout_ms; 0; 0; 0];
cmd_return_final  = [2; final_pos_mm(:) * 1e3; phi_final_arcsec; theta_final_arcsec; 0];

if stop_tool_before_leave
    tail_cmds(:, end + 1) = cmd_end_tool_stop;
    tail_cmds(:, end + 1) = cmd_force_off;
    if z_up_mm > 0
        tail_cmds(:, end + 1) = cmd_lift_z;
    end
    tail_cmds(:, end + 1) = cmd_return_final;
else
    tail_cmds(:, end + 1) = cmd_force_off;
    if z_up_mm > 0
        tail_cmds(:, end + 1) = cmd_lift_z;
    end
    tail_cmds(:, end + 1) = cmd_end_tool_stop;
    tail_cmds(:, end + 1) = cmd_return_final;
end

n_head  = size(head_cmds, 2);
n_tail  = size(tail_cmds, 2);
N_total = n_head + M_ptabs + n_tail;

%% ========================== 6. 写入二进制 .dat 与读回校验 ==========================
if ~isfolder(output_dir)
    mkdir(output_dir);
end

if isempty(custom_filename)
    [~, src_name, ~] = fileparts(vel_path);
    src_tag = regexprep(src_name, '^vel_plan_', '');
    base_name = sprintf('ctrl_%s_c%s_%s_z%s_%gN_rev%g_rot%g', ...
        src_tag, fmtNumToken(xc), fmtNumToken(yc), fmtNumToken(z_approach_mm), ...
        force_target_N, rev_rpm, rot_rpm);
    base_name = strrep(base_name, '.', 'p');
else
    base_name = custom_filename;
end

dat_path = fullfile(output_dir, [base_name, '.dat']);
t_write_start = tic;
fid = fopen(dat_path, 'wb');
assert(fid ~= -1, '无法创建文件: %s', dat_path);
c_written = 0;
c_written = c_written + fwrite(fid, single(head_cmds), 'single', 'l');
c_written = c_written + fwrite(fid, ptabs_cmds,        'single', 'l');
c_written = c_written + fwrite(fid, single(tail_cmds), 'single', 'l');
fclose(fid);
t_write_s = toc(t_write_start);

expected_floats = double(N_total) * 7;
expected_bytes  = expected_floats * 4;
file_info = dir(dat_path);
assert(c_written == expected_floats && file_info.bytes == expected_bytes, ...
    '.dat 写入长度校验失败：写入 %d floats / %d bytes，期望 %d bytes', ...
    c_written, file_info.bytes, expected_bytes);

% 抽样读回校验（头指令、首末 PTABS、尾指令）
verifyDatReadback(dat_path, single(head_cmds), ptabs_cmds(:, 1), ptabs_cmds(:, end), ...
    single(tail_cmds), n_head, M_ptabs, n_tail);

%% ========================== 7. 可选导出 1 s 抽样预览 .csv ==========================
csv_path = '';
n_csv_rows = 0;
if strcmpi(csv_export_mode, 'preview')
    csv_path = fullfile(output_dir, [base_name, '_preview.csv']);
    stride_pt = max(1, round(preview_interval_s / dt_s));
    sample_idx = unique([1, stride_pt:stride_pt:M_ptabs, M_ptabs]);

    fid_csv = fopen(csv_path, 'w');
    assert(fid_csv ~= -1, '无法创建预览文件: %s', csv_path);
    fprintf(fid_csv, 'rec_idx,scan_time_s,cmd_name,cmd,x_or_p1,y_or_p2,z_or_p3,phi_or_p4,theta_or_p5,ticks_or_p7\n');

    % 写全部头部控制指令
    for k = 1:n_head
        c = single(head_cmds(:, k));
        fprintf(fid_csv, '%d,NaN,%s,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', ...
            k, CtrlCmdName(c(1)), c(1), c(2), c(3), c(4), c(5), c(6), c(7));
    end

    % 写抽样 MOVE_PTABS（首点 + 每 preview_interval_s 抽 1 点 + 末点）
    for i = 1:numel(sample_idx)
        m = sample_idx(i);
        c = ptabs_cmds(:, m);
        fprintf(fid_csv, '%d,%.3f,%s,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', ...
            n_head + m, m * dt_s, 'MOVE_PTABS', c(1), c(2), c(3), c(4), c(5), c(6), c(7));
    end

    % 写全部尾部控制指令
    for k = 1:n_tail
        c = single(tail_cmds(:, k));
        fprintf(fid_csv, '%d,NaN,%s,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g\n', ...
            n_head + M_ptabs + k, CtrlCmdName(c(1)), c(1), c(2), c(3), c(4), c(5), c(6), c(7));
    end

    fclose(fid_csv);
    n_csv_rows = n_head + numel(sample_idx) + n_tail;
end

t_total_s = toc(t_all_start);

%% ========================== 8. 打印完整生成摘要 ==========================
fprintf('================================================================\n');
fprintf('机器人 CTRL 修形轨迹指令文件已生成（二进制读回校验 PASS）:\n');
fprintf('  输入规划文件 : %s\n', vel_path);
fprintf('  输出 DAT     : %s\n', dat_path);
fprintf('  记录与体积   : 总计 %d 条 (头 %d + PTABS %d + 尾 %d) | %.2f MB | 写盘 %.2f s (总耗时 %.2f s)\n', ...
    N_total, n_head, M_ptabs, n_tail, expected_bytes / (1024^2), t_write_s, t_total_s);
if ~isempty(csv_path)
    fprintf('  抽样预览 CSV : %s (%d 行, 抽样间隔 %.2f s)\n', csv_path, n_csv_rows, preview_interval_s);
end
fprintf('----------------------------------------------------------------\n');
fprintf('坐标与安全校核:\n');
fprintf('  工件中心/偏航: center=(%.3f, %.3f) mm | yaw=%.2f° | 姿态=(%.2f°, %.2f°)\n', ...
    xc, yc, workpiece_yaw_deg, phi_deg, theta_deg);
fprintf('  高度配置     : z_safe=%.3f mm (z_approach+%.1f) -> z_approach=%.3f mm -> 离面+%.1f mm -> final(%.1f,%.1f,%.1f)\n', ...
    z_safe_mm, z_safe_offset_mm, z_approach_mm, z_up_mm, final_pos_mm(1), final_pos_mm(2), final_pos_mm(3));
fprintf('  机器人 XY 域 : X=[%.3f, %.3f] mm | Y=[%.3f, %.3f] mm | Z=[%.3f, %.3f] mm\n', ...
    x_min_r, x_max_r, y_min_r, y_max_r, z_min_r, z_max_r);
fprintf('  扫描时长/步距: %.3f s (%.2f min) | 首步=%.5f mm | 1ms最大步距=%.5f mm (等效 %.2f mm/s)\n', ...
    M_ptabs * dt_s, M_ptabs * dt_s / 60.0, first_step_mm, max_step_actual_mm, max_step_actual_mm / dt_s);
fprintf('工艺参数:\n');
fprintf('  恒力控参数   : mode=%d | F_target=%.2f N | F_contact=%.2f N | ramp=%.4f N/ms | max_adj=%.0f μm\n', ...
    force_mode, force_target_N, force_contact_N, force_ramp_step_N, max_adjust_um);
fprintf('  稳力与电机   : ±%.2f N 持续 %d ms | 公转=%.1f rpm | 自转=%.1f rpm (wait_ready=%d)\n', ...
    force_wait_tol_N, force_wait_settle_ms, rev_rpm, rot_rpm, tool_wait_ready);
fprintf('  离面顺序     : %s\n', ternaryStr(stop_tool_before_leave, ...
    'TOOL_STOP -> FORCE_OFF -> +Z抬升 -> MOVEABS(final)', ...
    'FORCE_OFF -> +Z抬升 -> TOOL_STOP -> MOVEABS(final)'));
fprintf('----------------------------------------------------------------\n');
fprintf('头尾控制指令与扫描首末点明细:\n');
for k = 1:n_head
    c = single(head_cmds(:, k));
    fprintf('  [%8d] %-16s : [%g, %.3f, %.3f, %.3f, %.3f, %.3f, %g]\n', ...
        k, CtrlCmdName(c(1)), c(1), c(2), c(3), c(4), c(5), c(6), c(7));
end
c_first = ptabs_cmds(:, 1);
c_last  = ptabs_cmds(:, end);
fprintf('  [%8d] %-16s : [%g, %.3f, %.3f, %.3f, %.3f, %.3f, %g]  <-- 扫描首点\n', ...
    n_head + 1, 'MOVE_PTABS', c_first(1), c_first(2), c_first(3), c_first(4), c_first(5), c_first(6), c_first(7));
if M_ptabs > 2
    fprintf('      ...   (共 %d 条 1 kHz MOVE_PTABS 指令，Z 恒定 %.1f μm)   ...\n', M_ptabs, z_approach_um);
end
if M_ptabs >= 2
    fprintf('  [%8d] %-16s : [%g, %.3f, %.3f, %.3f, %.3f, %.3f, %g]  <-- 扫描末点\n', ...
        n_head + M_ptabs, 'MOVE_PTABS', c_last(1), c_last(2), c_last(3), c_last(4), c_last(5), c_last(6), c_last(7));
end
for k = 1:n_tail
    c = single(tail_cmds(:, k));
    fprintf('  [%8d] %-16s : [%g, %.3f, %.3f, %.3f, %.3f, %.3f, %g]\n', ...
        n_head + M_ptabs + k, CtrlCmdName(c(1)), c(1), c(2), c(3), c(4), c(5), c(6), c(7));
end
fprintf('================================================================\n');

%% ========================== 9. 机器人坐标系 2D / 3D 进退刀预览 ==========================
if show_plot
    fig = figure('Name', '机器人 CTRL 运行轨迹预览', 'Color', 'w', 'Position', [70, 80, 1280, 560]);
    tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(tl, sprintf('机器人坐标系 CTRL 轨迹预览 [中心=(%.1f, %.1f) | z_{approach}=%.1f mm | 时长 %.2f min]', ...
        xc, yc, z_approach_mm, M_ptabs * dt_s / 60.0), 'FontWeight', 'bold');

    p_stride = max(1, floor(M_ptabs / 15000));
    p_idx = unique([1:p_stride:M_ptabs, M_ptabs]);
    xp = x_robot_mm(p_idx);
    yp = y_robot_mm(p_idx);
    zp = repmat(z_approach_mm, numel(p_idx), 1);

    % 左图：机器人基坐标系 XY 平面
    ax1 = nexttile(tl);
    hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on'); axis(ax1, 'equal');
    plot(ax1, xp, yp, 'b-', 'LineWidth', 0.9, 'DisplayName', 'MOVE\_PTABS 扫描路径');
    plot(ax1, xc, yc, 'k+', 'MarkerSize', 10, 'LineWidth', 1.6, 'DisplayName', '工件中心');
    plot(ax1, start_x_robot, start_y_robot, '^', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.10 0.72 0.25], 'MarkerEdgeColor', 'k', 'DisplayName', '扫描起点');
    plot(ax1, x_robot_mm(end), y_robot_mm(end), 's', 'MarkerSize', 8, ...
        'MarkerFaceColor', [0.88 0.18 0.18], 'MarkerEdgeColor', 'k', 'DisplayName', '扫描终点');
    plot(ax1, final_pos_mm(1), final_pos_mm(2), 'ko', 'MarkerSize', 7, ...
        'MarkerFaceColor', 'y', 'DisplayName', '复位安全位');
    if enable_workspace_check
        rectangle(ax1, 'Position', [robot_x_lim_mm(1), robot_y_lim_mm(1), ...
            diff(robot_x_lim_mm), diff(robot_y_lim_mm)], ...
            'EdgeColor', 'r', 'LineStyle', '--', 'LineWidth', 1.1);
    end
    hold(ax1, 'off');
    xlabel(ax1, 'Robot X (mm)'); ylabel(ax1, 'Robot Y (mm)');
    title(ax1, '机器人坐标系 XY 轨迹与工作空间边界');
    legend(ax1, 'Location', 'best');

    % 右图：3D 进退刀与扫描全流程
    ax2 = nexttile(tl);
    hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
    % 两段趋近示意
    plot3(ax2, [final_pos_mm(1), start_x_robot, start_x_robot], ...
               [final_pos_mm(2), start_y_robot, start_y_robot], ...
               [final_pos_mm(3), z_safe_mm,     z_approach_mm], ...
               'g--o', 'LineWidth', 1.5, 'MarkerSize', 5, 'DisplayName', '两段趋近 (z_{safe}->z_{approach})');
    % 平面扫描
    plot3(ax2, xp, yp, zp, 'b-', 'LineWidth', 0.9, 'DisplayName', '恒力扫描段');
    % 垂直抬升 + 回复位安全位
    plot3(ax2, [x_robot_mm(end), x_robot_mm(end), final_pos_mm(1)], ...
               [y_robot_mm(end), y_robot_mm(end), final_pos_mm(2)], ...
               [z_approach_mm,   z_approach_mm + z_up_mm, final_pos_mm(3)], ...
               'r-.s', 'LineWidth', 1.5, 'MarkerSize', 5, 'DisplayName', '抬升离面与复位');
    hold(ax2, 'off');
    xlabel(ax2, 'Robot X (mm)'); ylabel(ax2, 'Robot Y (mm)'); zlabel(ax2, 'Robot Z (mm)');
    title(ax2, '3D 进退刀与恒力扫描全流程');
    view(ax2, 35, 25);
    legend(ax2, 'Location', 'best');
end

%% ========================== 本地辅助函数 ==========================

function verifyDatReadback(dat_path, head_s, first_pt_s, last_pt_s, tail_s, n_head, m_pt, n_tail)
    fid = fopen(dat_path, 'rb');
    assert(fid ~= -1, '读回校验失败：无法打开 %s', dat_path);
    cleanupObj = onCleanup(@() fclose(fid)); %#ok<NASGU>

    % 校验头部全部指令
    rd_head = fread(fid, [7, n_head], 'single=>single', 0, 'l');
    assert(isequal(rd_head, head_s), '.dat 读回校验失败：头部控制指令不一致');

    % 校验首条 MOVE_PTABS
    rd_first = fread(fid, [7, 1], 'single=>single', 0, 'l');
    assert(isequal(rd_first, first_pt_s), '.dat 读回校验失败：首条 MOVE_PTABS 不一致');

    % 跳至末条 MOVE_PTABS 并校验
    offset_last_pt = (double(n_head) + double(m_pt) - 1.0) * 7.0 * 4.0;
    assert(fseek(fid, offset_last_pt, 'bof') == 0, '.dat 读回校验失败：fseek 失败');
    rd_last = fread(fid, [7, 1], 'single=>single', 0, 'l');
    assert(isequal(rd_last, last_pt_s), '.dat 读回校验失败：末条 MOVE_PTABS 不一致');

    % 校验尾部全部指令
    rd_tail = fread(fid, [7, n_tail], 'single=>single', 0, 'l');
    assert(isequal(rd_tail, tail_s), '.dat 读回校验失败：尾部控制指令不一致');
end

function fullpath = resolveInputPath(fname, search_dirs, dlg_title)
    if isempty(fname)
        dlg_dir = search_dirs{1};
        if ~isfolder(dlg_dir)
            dlg_dir = search_dirs{end};
        end
        [fn, fp] = uigetfile(fullfile(dlg_dir, '*.mat'), dlg_title);
        assert(~isequal(fn, 0), '用户取消选择文件: %s', dlg_title);
        fullpath = fullfile(fp, fn);
    elseif isfile(fname)
        fullpath = fname;
    else
        for k = 1:numel(search_dirs)
            cand = fullfile(search_dirs{k}, fname);
            if isfile(cand)
                fullpath = cand;
                return;
            end
        end
        error('找不到输入文件: %s', fname);
    end
end

function name = CtrlCmdName(cmd_id)
    switch round(double(cmd_id))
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
