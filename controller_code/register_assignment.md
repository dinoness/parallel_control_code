### 现有资源
#### TABLE
超大数组，可存储float64

##### 用法
1）TABLE 指令读写数据
TABLE(0) = 10 'TABLE(0)赋值 10
TABLE(10,100,200,300) '批量赋值，TABLE(10)赋值 100，TABLE(11)赋值 200，TABLE(12)赋值 300

打印数据
PRINT TABLESTRING(100,3) '字符串格式打印数据，转换为ASCII 码（100，101，102）

'''
PRINT TSIZE '打印出控制器 TABLE 大小 
TSIZE=10000 '设置 TABLE 的大小，不能超过控制器TABLE 最大SIZE 
'''

#### FLASH
读写次数有限，建议写不常改的参数，需要对具体的块进行操作，需要注意块的大小
写入：
FLASH_WRITE 1，VAR，ARRAY1，ARRAY2
读取：
FLASH_READ 1，VAR，ARRAY1，ARRAY2 '读取次序与写入次序一致

当前分配：无（标定参数已改用 VR 保存，避免 FLASH 磨损）

#### VR
掉电保存寄存器组，32 位浮点，可无限次读写，掉电保存约 10 年；容量较小（一般 1024，最新系列 8000），适合保存需频繁修改的参数。VR / VR_INT / VRSTRING 共用同一空间。
写入：
VR(0) = 10.58
读取：
aaa = VR(0)

当前分配：VR(0) 保存工具重力标定 `g_tool` 原始码；Qt 标定后写入，控制器 `STATUS_INIT()` 启动时读取到 TABLE(427)。

#### VR
具有掉电存储功能，但是容量较小，通常用于紧急存储参数
VR：32位浮点
VR_INT：整型
VRSTRING：字符串

写入：
VR(0) = 10.58
VRSTRING(0,4) = "abc"

读取：
aaa = VR(0)
PRINT VRSTRING(0,4)

#### MODBUS
符合MODBUS通讯协议，掉电不保存
MODBUS在给定的存储空间下，可以以不同的数据进行存储，以16位INT作为一个单元，不同模式之间的地址要注意区分。具体占用方式见手册，为了方便起见，只用REG形式，即16位INT类型的数进行存储。
MODBUS_BIT（位寄存器）0~7999
MODBUS_REG（位寄存器）0~7999


### 资源需求
#### 1. 轨迹（连续运动指令）
数据区，一条指令7个数据，一个指令组100条指令，目前分配10个指令组，需要**7000**个位置
数据状态区，判断指令的状态，一个指令组对应一个状态，**10**个
#### 2. 点动指令
数据区，一条指令7个数据，一个指令组1条指令，目前分配1个指令组，需要**7**个位置
数据状态区，判断指令的状态，一个指令组对应一个状态，**1**个
#### 3. 单轴运动指令
数据区，一条指令7个数据，一个指令组1条指令，目前分配1个指令组，需要**7**个位置
数据状态区，判断指令的状态，一个指令组对应一个状态，**1**个
#### 4. 结构参数
##### 闭环矢量法
关节轴位置：5
关节参数：35
单位参数：1
合计：41

闭环矢量法下的分配：
0-4，关节脉冲系数
5-19，静平台关节坐标
20-34，动平台关节坐标
35-39，支链初始长度
40，长度系数

##### POE法，含正解
关节轴位置：5
关节参数：204
单位参数：1
合计：210

#### 5. 传感器数据
待定

#### 6. 状态量

#### 7. 事件序列
##### 优先级配置
紧急：停止
中等：运动完成（由控制器发送）
一般：上位机发送其他

##### 需求量
每个等级事件各一个


### 资源分配
#### TABLE
0-299，机器人结构参数
300-349，单轴运动指令数据
  - 每条指令 7 个 float：`cmd_id, j1..j5, speed`；cmd_id 仅支持 1=MOVE（相对运动）；第 7 字段为速度（mm/s，上限 20，控制器侧限幅 MAX_MANUAL_SPEED）
350-399，点动指令数据
  - 每条指令 7 个 float：`cmd_id, x, y, z, phi, theta, speed`；cmd_id 支持 1=MOVE（相对直线）、2=MOVEABS（绝对直线）；第 7 字段为速度（mm/s，上限 20）
400，公转电机目标转速，单位 rpm；非零，绝对值不超过 2000，负数表示反转
401，自转电机目标转速，单位 rpm；非零，绝对值不超过 2000，负数表示反转
402-409，预留
410-426，力传感器适配与法向力控参数（详见 `global_config.bas` 的 `FORCE_CFG_*` 偏移）
  - 410=硬件适配启用，411=数据有效，412=单调递增采样序号，413-418=六轴原始值
  - 419=标度，420=零位，421=过力阈值，422=修正量硬限幅，423=修正速度限幅
  - 424=接触判定周期数，425=Z 修正方向，426=断流周期阈值（单位 10ms，默认 1）
  - C 力控的标度、过力阈值和接触判定周期数已固定为宏，不再读取 419、421、424；419/420 仍供 Qt 的显示换算使用
  - 采集与适配全部在 C 侧 ForceSample 完成：每伺服周期读 AIN(33)、算术回绕恢复有符号原始码、写入 29450+ 的 1kHz 环形区并返回采样计数；使能判断也在 C 内（直读 410）；力控计算与采集同周期同源，控制路径不经过 TABLE
  - 总线周期 1ms 与伺服周期 1:1，不再读取 CycleCounter；EL3702 超采样系数须为 1，否则 AIN(33) 只是块内第一个（最旧）采样
  - 411/412/415 仅为 10ms 低频调试镜像（供 ZDevelop 观察）；断流检测、NODE_STATUS 在 BASIC 的 10ms 低频段执行；禁止在周期中断中执行阻塞式通信
  - EL3702 原生输出有符号 INT16（±10V 对应 ±32767）；ZMC 的 AIN 若按无符号 0-65535 返回，由 C 侧 ForceSample 用算术回绕恢复
  - Qt 仅读取 419/420 用于 Fz 显示换算；上位机力数据来自 29450 起的 1kHz 环形区（Qt 每 50ms 批量读取，显示取每批第一帧）；21000 起的状态帧为 16 通道，不再携带力信号
  - 节点 6 为 EK1100，节点 7 为 EL3702，Fz 接 EL3702 CH1；AIN(32)=CH1 CycleCounter，AIN(33)=CH1 模拟量原始码
427，水平放置时采集的 Fz 原始码 `g_tool`；`CtrlPara` 在每段力控开始前读取并换算为 N；掉电持久化备份在 VR(0)（原 FLASH 块 1 已废弃）
428-432，C 写入 BASIC 的五维调整量 `p_adj[0..4]`：dx、dy、dz、dphi、dtheta
433-437，保留（原为 BASIC→C 位姿中转，已改为 C 侧 `motionrt_getpuldpos` 直接读取轴 9/10 的 DPOS，不再经 TABLE）
438-439，力控实时诊断/等待状态只读槽（C 侧 `ForceCtrlMgr` 写入，`CtrlClear` 清零）：
  - 438=`f_remove_tool`（重力补偿后的当前实际接触力，单位 N）
  - 439=接触力达标等待状态（`0=未就绪/未启用`，`1=斜坡完成且连续稳态达标`，`-1=等待超时`；供 `CMD_FORCE_WAIT_READY` 单次读取）
440-449，力控在线调参区（预留 10 个槽位，当前 C 侧启用 440-443 对应 Qt 的 Para1..Para4；开机 `CtrlInit()` 写入 C 默认值，每次力控段初始化 `CtrlPara()` 读取生效，热路径不读本区）
  - 440 (Para1)=`_rc_para.enable`（0=关，非0=开）、441 (Para2)=`_rc_para.lead_m` (ms)、442 (Para3)=`_rc_para.kr * 1e6` (um/N，规避 ZAux TABLE 4 位小数截断，默认 10 对应 1e-5 m/N)、443 (Para4)=`_rc_para.gamma`、444-446=预留
  - 447-449=RC 实时诊断只读槽（C 侧每周期写入，Qt 仅读写 440-446 无冲突）：447=RC 状态码（0=关/搜索，1=门控1拦截，2=门控3测速拦截，3=攒周期/稳态等待，4=已激活）、448=轴5实测滤波转速 `rpm_actual_filt` (rpm，由 `ForceSample` 1kHz 常驻更新，普通段与力控段均有效)、449=RC 当前输出 `u_rc` (um)
  - 更换槽位绑定时只需同步修改 `force_control.h` 的 `FORCE_TUNE_PARAM_ACTIVE` 与 `force_control.c` 中的 `ForceTuneWriteDefaultsToTable()` / `ForceTuneLoadFromTable()`
450-999，预留（原自转运行电流参数已废弃）
  - 公转为 EtherCAT 第 6 个从站、轴号 5，ATYPE=66、DRIVE_PROFILE=20，通过 DAC 调速，DAC=0 停止
  - EK1100 与 EL3702 分别为节点 6、7，均不占用电机轴号；总线期望设备数为 8，电机轴数仍为 6
  - EtherCAT 速度模式的 DAC 单位为脉冲数/秒；23 位编码器直驱且无额外电子齿轮缩放时，每转 8388608 脉冲
  - TOOL_REV_PULSES_PER_REV=8388608，TOOL_DAC_PER_RPM=每转脉冲数/60；例如 10rpm 对应 DAC≈1398101.33
  - 自转使用 ZMC406-V2 高速 OUT0 硬件 PWM 输出脉冲，OUT4 为方向，OUT5 为高有效使能；OUT0 与 AXIS6 复用，初始化必须设置 ATYPE(6)=0 释放普通输出，ATYPE=3 为编码器轴而非虚拟轴
  - 每转 3200 脉冲，PWM 频率(Hz)=|rpm|×3200/60；10rpm 对应 266.67Hz，500rpm 对应 13333.33Hz，2000rpm 对应 53333.33Hz，低于 OUT0 的 400kHz 上限
  - 正转速 OUT4=ON，负转速 OUT4=OFF，PWM 占空比为 0.5；启动时先使能并设置方向，再输出 PWM
  - 停止时先 `STOPTASK TASK_TOOL_ROT` 终止加速任务，再设 PWM_DUTY(0)=0，关闭 OUT0、OUT4 和 OUT5；不使用 VMOVE
  - 梯度加速由独立按需任务 `TASK_TOOL_ROT(6)`（`TOOL_ROTATION_RAMP_TASK`）执行：从 100rpm 起步，每 100ms 变化 20rpm，达到目标转速后自动退出释放任务槽；同向调速直接续接梯度，反转先停 PWM 再重新起步
1000-9999，轨迹数据
21000-29449，状态监控环形区（header 2 + 384 帧 × 16 通道，实际占用 21000-27145；ctrl_mgr.bas 每 10 个伺服周期在一个周期内用一条 TABLE 指令采集完整帧，1kHz 总线 → 100Hz，上位机 0.1s 批量读取约 10 帧）
  - 384 帧在 100Hz 下覆盖 3.84s；力信号不进入本区，只走 29450+ 的 1kHz 环形区（C 侧 ForceSample 写入）
  - 要求 TSIZE ≥ 29450（main.bas 初始化最前面已设置 TSIZE = 34000）
  - header：TABLE(21000)=frame_counter，TABLE(21001)=write_index（下一帧写入位置）
  - 每帧布局：[0-4] dL(um) / [5-9] 扭矩(‰) / [10-14] 末端 x,y,z,phi,theta / [15] ee_valid / [16-21] 六轴力/力矩原始值
  - 不上传编码器及换算力、目标力、Z 修正量、力控模式、传感器状态等派生状态
29450-31499，独立高频 Fz 环形区（header 2 + 2048 帧 × 1 通道，FORCE_SAMPLE 每伺服周期写入一帧，1kHz）
  - TABLE(29450)=frame_counter，TABLE(29451)=write_index；TABLE(29452)起为 Fz 原始码，header最后提交
  - 1kHz 下覆盖 2.048s；Qt 每 50ms 批量读取，录制格式为 frame_counter,time_ms,fz_raw,fz_N
  - High-fre Force 录制检测到覆盖丢帧时停止并提示；All channels 仍使用上述 100Hz 全通道状态区
31500-33289，预留

轨迹数据区（1000-9999）布局：
- 10 个指令组，每组 100 条指令，每条 7 个数（一组占 700 个 TABLE 位置）
- 每条指令：`cmd_id, p1, p2, p3, p4, p5, p7`
- 普通运动：1=MOVE、2=MOVEABS、9=MOVE_PT、10=MOVE_PTABS、20=MOVE_DELAY；PT 第 7 字段为 ticks，DELAY 第 7 字段为毫秒
- 30=FORCE_CFG：`[30, mode, target_N, contact_N, ramp_step_N, max_adjust_um, reserved]`；`ramp_step_N` 单位为 N/控制周期，mode=1 接触搜索，mode=2 恒力保持
- 31=FORCE_OFF：结束当前力控段；0=CMD_NONE：结束整条轨迹
- 32=FORCE_WAIT_READY：`[32, force_tol_N, settle_ms, timeout_ms, 0, 0, 0]`；仅力控段合法，原地 1kHz 力控闭环等待斜坡完成且 `|Fz - target_N| <= force_tol_N` 连续 `settle_ms` 毫秒（超时报 1015）
- 33=FORCE_HOLD：`[33, 0, 0, 0, 0, 0, duration_ms]`；仅力控段合法，在当前 `nominal_pos` 以 1kHz 恒力闭环维持 `duration_ms` 毫秒
- 40=TOOL_START：`[40, rev_rpm, rot_rpm, wait_ready, timeout_ms, 0, 0]`；普通段/力控段均合法，非零转速才启动对应电机；`wait_ready=0` 握手完成即推进，`wait_ready=1` 等待公转实测转速与自转梯度双到位（超时报 1016）
- 41=TOOL_STOP：`[41, stop_mask, wait_stop, timeout_ms, 0, 0, 0]`；普通段/力控段均合法，`stop_mask` 0/3=全停、1=仅公转、2=仅自转；`wait_stop=1` 等待停转确认
- 第 g 组起始地址 = 1000 + g × 700；组状态寄存器为 MODBUS_REG(50 + g)
- 普通 TRAJ 不接受 FORCE_CFG/FORCE_OFF/FORCE_WAIT_READY/FORCE_HOLD/TOOL_START/TOOL_STOP；完整混合加工文件使用 EVENT_CTRL，由 `CTRL_TRACE_STEP()` 作为唯一 TABLE 消费者
- CTRL 普通段支持普通运动指令及 TOOL_START/TOOL_STOP（普通段触发工具前先等待前置运动 IDLE）；FORCE_CFG 后等待普通运动完成，力控段支持 PT/PTABS、FORCE_WAIT_READY、FORCE_HOLD、TOOL_START/TOOL_STOP、FORCE_CFG、FORCE_OFF
- 轨迹工具启停通过全局请求标志与主循环异步握手执行（主循环周期 10ms），不阻塞 1kHz 中断且不破坏中断轴组 BASE；力控段工具等待期间 1kHz 恒力闭环持续运行
- 力控段内部统一转换为 ticks=1 的绝对 PT 目标 `nominal_pos + adj_pos`；CMD_NONE 前必须 FORCE_OFF，最后等待所有轴 IDLE 才上报完成
- 上位机发送器自动附加 CMD_NONE，.dat 文件不需要手工填写结束记录

#### MODEBUS_REG
0-49，系统状态指示
50-69，轨迹数据状态
70-79，点动数据状态
80-89，单轴数据状态
90-99，事件序列(每个位置代表一个等级)
  - 11=公转启动/调速，12=公转停止，13=自转启动，14=自转停止；均由 Level 2 (REG 92) 下发
  - 15=共同启动/调速，16=共同停止；共同启动先写 TABLE(400)、401，再只写一次 REG92，控制器直接依次调用现有公转、自转启动函数
  - 工具事件独立于机器人 FSM，不改变 system_state、motion_mode、active_task
  - 任一工具处于命令 ON 时拒绝 HOME；Homing/Error/Estop 状态禁止启动工具
  - 普通 STOP 仅停止机器人轴 0-4，不停止工具；ESTOP 停止全部工具并清除工具命令状态
  - 工具相关错误码：1013=工具运行中禁止回零，1014=工具转速非法，1015=等待接触力达标超时，1016=轨迹工具同步/稳速等待超时