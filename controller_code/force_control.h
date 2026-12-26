#ifndef _FORCE_CONTROL_H
#define _FORCE_CONTROL_H

#include "zmcbuildin.h"
#include "myeigen.h"

// 生命周期函数返回值
#define FORCE_CTRL_OK                 0
#define FORCE_CTRL_ERROR             -1
#define FORCE_CTRL_PARAM_ERROR       -2

// 周期计算返回值，与BASIC中的传感器状态保持一致
#define FORCE_SENSOR_INVALID          2
#define FORCE_SENSOR_VALID            1
#define FORCE_SENSOR_OVERLIMIT        4

// 等待接触力达标状态（写入 TABLE[439]，供 BASIC 热路径单次读取）
#define FORCE_WAIT_IDLE               0
#define FORCE_WAIT_READY              1
#define FORCE_WAIT_TIMEOUT           -1

// 固定传感器与接触判定参数
#define FORCE_SENSOR_SCALE            (49.03325f / 32768.0f)
#define FORCE_MAX_FORCE               45.0f
#define FORCE_CONTACT_TICKS_REQUIRED  2

// 搜索阶段每周期的蠕行步长，单位m（2e-7 = 0.2um/拍，1kHz 下约 0.2mm/s）
#define FORCE_V_MAX_SEARCH            2e-7f
// 保持阶段阻抗输出的单周期位移限幅，单位m
#define FORCE_V_MAX_HOLD              1e-5f

// 力控TABLE地址；g_tool保存水平放置时的Fz原始码
#define FORCE_TABLE_REV_SPEED         400   // 公转目标转速(rpm)，与 global_config.bas 同步
#define FORCE_TABLE_G_TOOL            427
#define FORCE_TABLE_ADJ_BEGIN         428
// 433-437 保留：位姿改由 C 侧 motionrt_getpuldpos 直接读取，不再经 TABLE 中转
// 438-439 力控实时诊断/等待状态只读槽（C 侧写入，供 BASIC CMD_FORCE_WAIT_READY 使用）
#define FORCE_TABLE_DIAG_FORCE        438   // 重力补偿后的当前实际接触力 f_remove_tool (N)
#define FORCE_TABLE_WAIT_STATE        439   // 等待接触力达标状态：0=未就绪, 1=已达标, -1=超时
// 在线调参区（TABLE[440..449]，预留 10 槽，当前 C 侧启用前 4 槽，与 global_config.bas 同步）
#define FORCE_TABLE_TUNE_BEGIN        440
#define FORCE_TUNE_PARAM_CAPACITY     10
#define FORCE_TUNE_PARAM_ACTIVE       4
// RC 实时诊断只读槽（借用 TABLE[447..449]，Qt 仅读写 440..446，无冲突）
#define FORCE_TABLE_RC_DIAG_STATE     447   // 0=关闭, 1=门控1拦截, 2=门控3测速拦截, 3=攒周期/稳态等待, 4=已激活
#define FORCE_TABLE_RC_DIAG_RPM       448   // 轴5实测滤波转速 (rpm)
#define FORCE_TABLE_RC_DIAG_OUT_UM    449   // RC 当前输出 (um)

// 公转轴编码器参数（与 global_config.bas 中 TOOL_REVOLUTION_AXIS / TOOL_REV_PULSES_PER_REV 同步）
#define FORCE_TOOL_REV_AXIS           5u
#define FORCE_TOOL_REV_PULSES_PER_REV 8388608.0f

// 重复控制（并联插入式零相位 RC）缓冲区与 FIR 常数
// 采样周期 1ms (1kHz)；2048 缓冲支持最低 35 rpm (N≈1714)，最高 300 rpm (N=200)
#define RC_BUF_SIZE                   2048u
#define RC_BUF_MASK                   (RC_BUF_SIZE - 1u)
#define RC_FIR_HALF_LEN               30u   // 61 点对称零相位低通 FIR (fc≈15Hz, 避开 20-22Hz 模态)
#define RC_RPM_MIN                    35.0f
#define RC_RPM_MAX                    305.0f
#define RC_RPM_ERR_RESET_TICKS        50u   // 门控3测速连续超限该拍数(ms)后才复位 RC，防瞬时负载波动误清零

// 以下地址与 global_config.bas 一一对应，任何一侧修改另一侧必须同步
// 力传感器适配参数区（TABLE_FORCE_CFG_BEGIN）
#define FORCE_TABLE_CFG_BEGIN         410
#define FORCE_CFG_ENABLE_OFFSET       0     // 410: 1=启用传感器采集
// 高频Fz独立环形区：header = 帧计数 + 写索引；数据先写、header 最后提交
#define FORCE_STREAM_TABLE_BASE       29450
#define FORCE_STREAM_DATA_BEGIN       29452
#define FORCE_STREAM_FRAMES           2048
// EL3702 CH1 模拟量输入编号（BASIC 侧 FORCE_AIN_BASE + 1）
#define FORCE_AIN_NUM                 33

typedef struct
{
    // 每段力控指令
    fp32 f_target;
    fp32 contact_threshold;
    fp32 ramp_step;       // N/控制周期
    fp32 adj_max;         // 搜索位移限幅，C内部统一为m（保持阶段PID限幅为0.5*adj_max）
} ForceMgrParams;

typedef struct
{
    // 阻抗连续参数
    fp32 m;
    fp32 b;
    fp32 k;
    fp32 T;

    // 离散公式缓存系数
    fp32 c_f;
    fp32 c_e1;
    fp32 c_e2;

    // 阻抗算法离散历史
    fp32 e1;
    fp32 e2;
} ImpedanceParams;

typedef struct
{
    fp32 kp;
    fp32 ki;
    fp32 kd;

    fp32 ui_max;     // 积分项最大输出位移，单位m（直接限积分输出，避免小ki下稳态行程被锁死）

    fp32 e_last;
    fp64 u_i;        // 积分输出位移累加值，单位m（fp64避免小ki累加时的浮点舍入死区）
    fp32 out_last;
}PIDParams;

typedef struct
{
    // 重复控制可调参数（CtrlInit 设默认值并写入 TABLE[440..449]，每次 CtrlPara 从 TABLE 读取，CtrlClear 不清除）
    uint8  enable;            // 0=关闭(纯PID), 1=开启并联插入式零相位 RC
    uint16 lead_m;            // 相位超前补偿拍数 m (ms)，典型 4~16
    fp32   kr;                // 学习增益 (m/N)，建议从 1e-5f (约 0.2*kp) 起步
    fp32   gamma;             // 内模遗忘因子，建议 0.95f~0.98f
    fp32   r_state_max;       // 内模状态限幅 (N)，防止长期累加发散
    fp32   out_max_ratio;     // RC 单项输出占总保持限幅 (0.5*adj_max) 的最大比例，如 0.6f
    fp32   rpm_tol_ratio;     // 轴5实测转速允许相对误差（如 0.12f 表示 ±12%）
    fp32   mean_err_tol;      // 整周期平均力误差稳态门控阈值 (N)，如 0.2f
    uint16 settle_ticks;      // 满足全部门控条件后再等待的稳定拍数 (ms)
    uint16 ramp_in_ticks;     // RC 激活后输出软切入拍数 (ms)，避免阶跃冲击
} RCParams;

typedef struct
{
    // 公转目标转速锁定与精确周期（轴5编码器实测转速独立常驻更新，跨段不复位）
    fp32   rpm_locked;        // 当前锁定的公转目标转速 (rpm)
    fp32   period_f;          // 精确小数周期 N = 60000 / rpm_locked (ms)
    uint16 period_int;        // 整周期取整窗长，用于整周期滑动平均去直流与门控

    // 整周期滑动误差窗（用于稳态平均力判据与去直流）
    uint32 e_write_idx;
    uint16 e_fill_count;
    fp64   err_sum_n;
    fp32   e_hist[RC_BUF_SIZE];

    // 门控与软切入状态
    uint16 rpm_err_count;
    uint16 settle_count;
    uint16 ramp_count;
    uint8  active;

    // 重复控制内模状态历史环形区
    uint32 r_write_idx;
    fp32   r_hist[RC_BUF_SIZE];
} RCState;

typedef struct
{
    // 接触搜索与参考力斜坡状态
    fp32 f_ref_effective;
    fp32 search_pos;      // 搜索阶段沿基坐标系Z轴的累计蠕行位移，单位m（负方向向工件靠近）
    fp32 contact_base;    // 接触瞬间沿基坐标系Z轴的位移基准，单位m；保持阶段直接叠加到基坐标系Z
    fp32 u_out_last;      // 保持阶段合流总输出上一拍历史（PID + RC），单位m，用于统一速度限幅
    uint16 contact_count;
    uint8 flag_contacted;

    // 接触力达标等待状态（CMD_FORCE_WAIT_READY 使用，全部在 C 热路径内判定）
    fp32   wait_tol;          // 期望力允许误差 (N)
    uint32 wait_settle_req;   // 连续满足容差所需拍数 (ms)
    uint32 wait_timeout_req;  // 总等待超时拍数 (ms)
    uint32 wait_settle_cnt;   // 当前已连续达标拍数
    uint32 wait_elapsed;      // 当前已等待总拍数
    uint8  wait_active;       // 1=正在等待接触力稳定达标
} ForceCtrlState;

int CtrlInit(void);
int CtrlPara(fp32 f_target, fp32 contact_threshold, fp32 ramp_step, fp32 max_adjust);
int ForceWaitCfg(fp32 force_tol, fp32 settle_ms, fp32 timeout_ms);
int CtrlClear(void);
int ForceSample(void);
int ForceCtrlMgr(void);

#endif
