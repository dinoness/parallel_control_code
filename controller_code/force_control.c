#include "force_control.h"

static TYPE_TABLE *p_table;
static ForceMgrParams _force_params;
static ImpedanceParams _impedance_para;
static ForceCtrlState _force_state;
static PIDParams _pid_para;
static RCParams _rc_para;
static RCState _rc_state;
static fp32 g_tool;  // 水平标定原始码换算后的力，单位N
static uint8 flag_init;

// 61 点对称零相位低通 FIR 系数半表（Hamming 窗，Fs=1000Hz，fc=15Hz，k=0..30）
// 0Hz:1.000, 2Hz:0.992, 5Hz:0.951, 10Hz:0.817, 14Hz:0.670, 20Hz:0.432, 30Hz:0.131, 40Hz:0.012
// 避开实测 20-22Hz 局部共振鼓包，严格零相位
static const fp32 k_rc_fir_half[RC_FIR_HALF_LEN + 1u] = {
    0.03777211f, 0.03762117f, 0.03717138f, 0.03643172f, 0.03541690f,
    0.03414693f, 0.03264664f, 0.03094494f, 0.02907414f, 0.02706902f,
    0.02496597f, 0.02280205f, 0.02061403f, 0.01843750f, 0.01630601f,
    0.01425025f, 0.01229742f, 0.01047062f, 0.00878843f, 0.00726461f,
    0.00590797f, 0.00472234f, 0.00370677f, 0.00285576f, 0.00215971f,
    0.00160544f, 0.00117679f, 0.00085530f, 0.00062096f, 0.00045291f,
    0.00033026f
};

// 力采集状态：采集、1kHz上传、力控计算三者同周期同源，不经过BASIC中转
static fp32 fz_raw;               // 本周期 Fz 有符号原始码
static uint32 stream_count;       // 高频环形区已提交帧数
static uint32 stream_write_index; // 高频环形区下一帧写入位置

// 公转轴5编码器常驻测速状态（在 ForceSample 中 1kHz 持续更新，CtrlClear 不清零，
// 保证普通段与力控段均可实时获取公转实测转速）
static int64  rev_mpos_last;
static uint8  rev_mpos_valid;
static fp32   rev_rpm_filt;


// 判断双精度浮点数是否为有限数（排除 NaN / +/-Inf），不依赖 <math.h> 宏
static int IsFiniteTableVal(TYPE_TABLE v)
{
    return ((v - v) == 0.0) ? 1 : 0;
}

// =========================================================================
// 在线调参槽位映射（TABLE[440..449]，预留 10 槽，当前启用 0..3）
// 注意：ZAux_Direct_GetTable 为 ASCII 4 位小数精度，微小增益统一按 um/N (×1e6) 存储。
// 更换绑定参数时，同步修改 FORCE_TUNE_PARAM_ACTIVE 与以下两个函数即可：
//   0 (T440 / Para1): _rc_para.enable     (0=关闭, 非0=开启)
//   1 (T441 / Para2): _rc_para.lead_m     (ms, uint16)
//   2 (T442 / Para3): _rc_para.kr * 1e6   (um/N，如 10.0 对应 1e-5 m/N)
//   3 (T443 / Para4): _rc_para.gamma      (内模遗忘因子)
//   4..9 (T444..T449): 预留（暂未启用）
// =========================================================================
static void ForceTuneWriteDefaultsToTable(void)
{
    int i;

    if(p_table == 0)
    {
        return;
    }

    for(i = 0; i < FORCE_TUNE_PARAM_CAPACITY; ++i)
    {
        p_table[FORCE_TABLE_TUNE_BEGIN + i] = 0.0;
    }

    p_table[FORCE_TABLE_TUNE_BEGIN + 0] = (TYPE_TABLE)_rc_para.enable;
    p_table[FORCE_TABLE_TUNE_BEGIN + 1] = (TYPE_TABLE)_rc_para.lead_m;
    p_table[FORCE_TABLE_TUNE_BEGIN + 2] = (TYPE_TABLE)(_rc_para.kr * 1e6f);
    p_table[FORCE_TABLE_TUNE_BEGIN + 3] = (TYPE_TABLE)_rc_para.gamma;
    // p_table[FORCE_TABLE_TUNE_BEGIN + 4] = (TYPE_TABLE)_rc_para.r_state_max;
    // p_table[FORCE_TABLE_TUNE_BEGIN + 5] = (TYPE_TABLE)_rc_para.out_max_ratio;
    // p_table[FORCE_TABLE_TUNE_BEGIN + 6] = (TYPE_TABLE)_rc_para.rpm_tol_ratio;
}

// 每次力控段初始化（CtrlPara）时从 TABLE 读取调参值。
// 不设业务上下限，仅做防崩溃底层保护（非 NaN/Inf、uint16 防负数/溢出）。
static int ForceTuneLoadFromTable(void)
{
    TYPE_TABLE raw[FORCE_TUNE_PARAM_ACTIVE];
    int i;

    if(p_table == 0)
    {
        return FORCE_CTRL_ERROR;
    }

    for(i = 0; i < FORCE_TUNE_PARAM_ACTIVE; ++i)
    {
        raw[i] = p_table[FORCE_TABLE_TUNE_BEGIN + i];
        if(!IsFiniteTableVal(raw[i]))
        {
            return FORCE_CTRL_PARAM_ERROR;
        }
    }

    if(raw[1] < 0.0 || raw[1] > 65535.0)
    {
        return FORCE_CTRL_PARAM_ERROR;
    }

    // 全部校验通过后一次性写入，避免部分参数生效
    _rc_para.enable = (raw[0] != 0.0) ? 1u : 0u;
    _rc_para.lead_m = (uint16)(raw[1] + 0.5);
    _rc_para.kr     = (fp32)raw[2] * 1e-6f;  // TABLE 单位 um/N -> C 内部 m/N
    _rc_para.gamma  = (fp32)raw[3];
    // _rc_para.r_state_max   = (fp32)raw[4];
    // _rc_para.out_max_ratio = (fp32)raw[5];
    // _rc_para.rpm_tol_ratio = (fp32)raw[6];

    return FORCE_CTRL_OK;
}


int CtrlInit(void)
{
    fp32 den;

    p_table = motionrt_gettableptr();
    if(p_table == 0)
    {
        flag_init = 0;
        return FORCE_CTRL_ERROR;
    }

    g_tool = 0.0f;

    // 高频环形区由 C 独占写入，初始化时清零状态并提交空 header
    fz_raw = 0.0f;
    stream_count = 0;
    stream_write_index = 0;
    p_table[FORCE_STREAM_TABLE_BASE] = 0.0;
    p_table[FORCE_STREAM_TABLE_BASE + 1] = 0.0;

    // 公转轴5常驻测速状态初始化
    rev_mpos_last = 0;
    rev_mpos_valid = 0;
    rev_rpm_filt = 0.0f;
    p_table[FORCE_TABLE_RC_DIAG_RPM] = 0.0;

    // 固定阻抗参数
    _impedance_para.m = 0.0f;
    _impedance_para.b = 38500.0f;
    _impedance_para.k = 5500.0f;
    _impedance_para.T = 0.001f;

    // pid参数
    // d=15抛光头，kp=5e-5f,ki=5e-7f,kd=5e-8f
    // d=10抛光头，kp=2e-5f,ki=1e-7f,kd=2e-8f
    _pid_para.kp = 2e-5f;
    _pid_para.ki = 1e-7f;
    _pid_para.kd = 2e-8f;
    _pid_para.ui_max = 2.0e-3f;   // 积分最大输出位移2mm（保持阶段同时受0.8*hold_adj_max约束）

    // 重复控制（并联插入式零相位 RC）C 内调参区
    // 整定顺序：先保持 kr=1e-5f、gamma=0.96f，试扫 lead_m (4/8/12/16) 找到收敛最快值，再逐步加大 kr (最高约 5e-5f)
    _rc_para.enable = 1;            // 0=关闭(纯PID)，1=开启重复控制
    _rc_para.lead_m = 20;            // 相位超前拍数 m (ms)
    _rc_para.kr = 2.0e-5f;          // 学习增益 (m/N)，保守起步约 0.2*kp
    _rc_para.gamma = 0.96f;         // 内模遗忘因子 (0.95~0.98)
    _rc_para.r_state_max = 25.0f;   // 内模状态限幅 (N)
    _rc_para.out_max_ratio = 0.6f;  // RC 单项输出最大占 0.5*adj_max 的 60%
    _rc_para.rpm_tol_ratio = 0.12f; // 轴5实测转速稳态门控容差 (±12%，覆盖圈内负载波动)
    _rc_para.mean_err_tol = 0.2f;   // 整周期平均力误差稳态门控阈值 (N)
    _rc_para.settle_ticks = 300;    // 门控满足后再等待稳定拍数 (300ms)
    _rc_para.ramp_in_ticks = 500;   // RC 软切入拍数 (500ms)

    // 缓存离散公式系数，周期计算中不再重复求幂和除法
    den = _impedance_para.m + _impedance_para.T * _impedance_para.b
          + _impedance_para.T * _impedance_para.T * _impedance_para.k;
    _impedance_para.c_f = _impedance_para.T * _impedance_para.T / den;
    _impedance_para.c_e1 = (_impedance_para.T * _impedance_para.b + 2.0f * _impedance_para.m) / den;
    _impedance_para.c_e2 = _impedance_para.m / den;

    // 将当前绑定的在线调参默认值同步写入 TABLE[440..449]，供 Qt 读取与力控初始化加载
    ForceTuneWriteDefaultsToTable();

    flag_init = 1;
    CtrlClear();
    return FORCE_CTRL_OK;
}


// 清零写回BASIC的五维调整量
static void ClearAdjustmentOutput(void)
{
    int i;

    if(p_table == 0)
    {
        return;
    }

    for(i = 0; i < 5; ++i)
    {
        p_table[FORCE_TABLE_ADJ_BEGIN + i] = 0.0;
    }
}

// 阻抗控制，输入和参考力单位为N，输出调整量单位为um
static fp32 ImpedanceCtrl(fp32 f_sensor, fp32 f_ref, fp32 v_max)
{
    fp32 f_err = f_sensor - f_ref;
    fp32 e0;
    fp32 delta_e;

    e0 = _impedance_para.c_f * f_err
         + _impedance_para.c_e1 * _impedance_para.e1
         - _impedance_para.c_e2 * _impedance_para.e2;

    // 单周期位移限幅
    delta_e = e0 - _impedance_para.e1;
    if(fabs(delta_e) > v_max)
    {
        e0 = _impedance_para.e1 + ((delta_e > 0.0f) ? v_max : -v_max);
    }

    if(fabs(e0) > _force_params.adj_max)
    {
        e0 = (e0 > 0.0f) ? _force_params.adj_max : -_force_params.adj_max;
    }

    _impedance_para.e2 = _impedance_para.e1;
    _impedance_para.e1 = e0;

    return e0 * 1e6f;
}

// 写入 RC 实时诊断状态到 TABLE[447..449]（只读观测，与 Qt 440..446 无冲突）
static void RCWriteDiag(uint8 state, fp32 u_rc_m)
{
    if(p_table == 0)
    {
        return;
    }

    p_table[FORCE_TABLE_RC_DIAG_STATE]  = (TYPE_TABLE)state;
    p_table[FORCE_TABLE_RC_DIAG_RPM]    = (TYPE_TABLE)rev_rpm_filt;
    p_table[FORCE_TABLE_RC_DIAG_OUT_UM] = (TYPE_TABLE)(u_rc_m * 1e6f);
}

// 清零重复控制学习记忆与门控状态（保留轴5编码器测速连续性，不清除 _rc_para 调参）
static void RCResetLearning(void)
{
    _rc_state.rpm_locked = 0.0f;
    _rc_state.period_f = 0.0f;
    _rc_state.period_int = 0;

    _rc_state.e_write_idx = 0;
    _rc_state.e_fill_count = 0;
    _rc_state.err_sum_n = 0.0;
    memset(_rc_state.e_hist, 0, sizeof(_rc_state.e_hist));

    _rc_state.rpm_err_count = 0;
    _rc_state.settle_count = 0;
    _rc_state.ramp_count = 0;
    _rc_state.active = 0;

    _rc_state.r_write_idx = 0;
    memset(_rc_state.r_hist, 0, sizeof(_rc_state.r_hist));
}

// 在历史环形区 r_hist 中，以 (write_idx - delay_f) 为中心执行 61 点零相位对称 FIR + 小数周期线性插值
static fp32 RCApplyQFilter(const fp32 *buf, uint32 write_idx, fp32 delay_f)
{
    uint32 d_int;
    fp32 frac;
    uint32 c0;
    uint32 c1;
    fp32 s0;
    fp32 s1;
    uint32 k;

    // 因果保护：最前瞻点 (write_idx - d_int + RC_FIR_HALF_LEN) 必须严格早于当前 write_idx
    if(delay_f < (fp32)(RC_FIR_HALF_LEN + 2u))
    {
        delay_f = (fp32)(RC_FIR_HALF_LEN + 2u);
    }

    d_int = (uint32)delay_f;
    frac = delay_f - (fp32)d_int;

    c0 = (write_idx - d_int) & RC_BUF_MASK;
    s0 = k_rc_fir_half[0] * buf[c0];
    for(k = 1u; k <= RC_FIR_HALF_LEN; ++k)
    {
        s0 += k_rc_fir_half[k] * (buf[(c0 + k) & RC_BUF_MASK] + buf[(c0 - k) & RC_BUF_MASK]);
    }

    if(frac < 1e-5f)
    {
        return s0;
    }

    c1 = (write_idx - d_int - 1u) & RC_BUF_MASK;
    s1 = k_rc_fir_half[0] * buf[c1];
    for(k = 1u; k <= RC_FIR_HALF_LEN; ++k)
    {
        s1 += k_rc_fir_half[k] * (buf[(c1 + k) & RC_BUF_MASK] + buf[(c1 - k) & RC_BUF_MASK]);
    }

    return (1.0f - frac) * s0 + frac * s1;
}

// 更新公转轴5编码器实测转速（在 ForceSample 中 1kHz 常驻调用）
static void RCUpdateRevSpeed(void)
{
    int64 mpos_now;
    int64 dp;
    fp32 rpm_inst;

    mpos_now = motionrt_getpulmpos(FORCE_TOOL_REV_AXIS);
    if(rev_mpos_valid == 0)
    {
        rev_mpos_last = mpos_now;
        rev_mpos_valid = 1;
        rev_rpm_filt = 0.0f;
        p_table[FORCE_TABLE_RC_DIAG_RPM] = 0.0;
        return;
    }

    dp = mpos_now - rev_mpos_last;
    rev_mpos_last = mpos_now;

    // 1ms 采样下的瞬时转速：(|dp| / 2^23) * 60000 rpm，时间常数约 200ms (fc≈0.8Hz) 一阶滤波，
    // 平滑每圈抛光摩擦负载起伏导致的瞬时转速纹波，同时保留停机/调速的快速响应
    rpm_inst = (fp32)fabs((double)dp) * (60000.0f / FORCE_TOOL_REV_PULSES_PER_REV);
    rev_rpm_filt = 0.995f * rev_rpm_filt + 0.005f * rpm_inst;
    p_table[FORCE_TABLE_RC_DIAG_RPM] = (TYPE_TABLE)rev_rpm_filt;
}

// 并联插入式零相位重复控制：内部完成门控判定、去直流、内模更新与软切入，输出单位为 m
static fp32 RCCtrlStep(fp32 f_err, fp32 f_remove_tool, uint8 ramp_done, uint8 total_saturated, fp32 rc_out_max)
{
    fp32 rpm_cmd;
    fp32 rpm_err;
    fp32 e_mean_n;
    fp32 e_rc;
    fp32 q_fb;
    fp32 r_now;
    fp32 delay_out;
    fp32 q_out;
    fp32 ramp_scale;
    fp32 u_rc;
    uint32 e_idx;
    uint32 r_idx;

    if(_rc_para.enable == 0)
    {
        if(_rc_state.active != 0 || _rc_state.e_fill_count != 0)
        {
            RCResetLearning();
        }
        RCWriteDiag(0u, 0.0f);
        return 0.0f;
    }

    // 读取公转目标转速指令 TABLE(400)
    rpm_cmd = (fp32)fabs((double)p_table[FORCE_TABLE_REV_SPEED]);

    // 门控1：目标力斜坡必须完成，且目标转速在合法范围内
    if(ramp_done == 0 || rpm_cmd < RC_RPM_MIN || rpm_cmd > RC_RPM_MAX)
    {
        if(_rc_state.active != 0 || _rc_state.e_fill_count != 0)
        {
            RCResetLearning();
        }
        RCWriteDiag(1u, 0.0f);
        return 0.0f;
    }

    // 门控2：目标转速变化（中途调速）时立即清空记忆，按新周期重新稳速并学习
    if(_rc_state.rpm_locked > 0.0f && fabs(rpm_cmd - _rc_state.rpm_locked) > 0.5f)
    {
        RCResetLearning();
    }

    // 门控3：校验轴5编码器实测转速是否稳定跟踪目标转速（带防抖，防止圈内瞬时负载抖动误清零）
    rpm_err = (fp32)fabs(rev_rpm_filt - rpm_cmd);
    if(rpm_err > _rc_para.rpm_tol_ratio * rpm_cmd)
    {
        if(_rc_state.rpm_err_count < RC_RPM_ERR_RESET_TICKS)
        {
            ++_rc_state.rpm_err_count;
        }
        if(_rc_state.active == 0)
        {
            if(_rc_state.rpm_err_count >= RC_RPM_ERR_RESET_TICKS && _rc_state.e_fill_count != 0)
            {
                RCResetLearning();
            }
            RCWriteDiag(2u, 0.0f);
            return 0.0f;
        }
        if(_rc_state.rpm_err_count >= RC_RPM_ERR_RESET_TICKS)
        {
            RCResetLearning();
            RCWriteDiag(2u, 0.0f);
            return 0.0f;
        }
        // 已激活且未满防抖阈值时保持相位连续，不中断本拍内模更新
    }
    else
    {
        _rc_state.rpm_err_count = 0;
    }

    // 首次锁定本次公转转速与精确周期
    if(_rc_state.rpm_locked <= 0.0f)
    {
        _rc_state.rpm_locked = rpm_cmd;
        _rc_state.period_f = 60000.0f / rpm_cmd;
        _rc_state.period_int = (uint16)(_rc_state.period_f + 0.5f);
        if(_rc_state.period_int < (uint16)(RC_FIR_HALF_LEN + 4u))
        {
            _rc_state.period_int = (uint16)(RC_FIR_HALF_LEN + 4u);
        }
        if(_rc_state.period_int > (uint16)(RC_BUF_SIZE - RC_FIR_HALF_LEN - 4u))
        {
            _rc_state.period_int = (uint16)(RC_BUF_SIZE - RC_FIR_HALF_LEN - 4u);
        }
    }

    // 维护整周期滑动平均误差（fp64 累加，消除长时间运行的浮点漂移）
    e_idx = _rc_state.e_write_idx & RC_BUF_MASK;
    if(_rc_state.e_fill_count >= _rc_state.period_int)
    {
        _rc_state.err_sum_n -= (fp64)_rc_state.e_hist[(_rc_state.e_write_idx - _rc_state.period_int) & RC_BUF_MASK];
    }
    else
    {
        ++_rc_state.e_fill_count;
    }
    _rc_state.e_hist[e_idx] = f_err;
    _rc_state.err_sum_n += (fp64)f_err;
    ++_rc_state.e_write_idx;

    // 尚未攒满 1 个完整周期前不激活 RC
    if(_rc_state.e_fill_count < _rc_state.period_int)
    {
        RCWriteDiag(3u, 0.0f);
        return 0.0f;
    }

    e_mean_n = (fp32)(_rc_state.err_sum_n / (fp64)_rc_state.period_int);

    // 门控4（未激活阶段）：以“整周期平均力误差收敛 + 非脱空接触”判定稳态接触
    if(_rc_state.active == 0)
    {
        if(fabs(e_mean_n) <= _rc_para.mean_err_tol && f_remove_tool > 0.0f)
        {
            ++_rc_state.settle_count;
            if(_rc_state.settle_count >= _rc_para.settle_ticks)
            {
                _rc_state.active = 1;
                _rc_state.ramp_count = 0;
            }
        }
        else
        {
            _rc_state.settle_count = 0;
        }
        RCWriteDiag(3u, 0.0f);
        return 0.0f;
    }

    // 去直流：仅让 RC 学习周期交流分量，直流与慢漂交给 PID 积分项
    e_rc = f_err - e_mean_n;

    // 内模状态更新：r(k) = gamma * Q(z, z^-1) * r(k - N) + e_rc(k)
    // 若上一拍总输出触发限幅，则冻结本拍新增误差学习（抗饱和），仅保留衰减记忆
    q_fb = RCApplyQFilter(_rc_state.r_hist, _rc_state.r_write_idx, _rc_state.period_f);
    if(total_saturated != 0)
    {
        r_now = _rc_para.gamma * q_fb;
    }
    else
    {
        r_now = _rc_para.gamma * q_fb + e_rc;
    }

    if(fabs(r_now) > _rc_para.r_state_max)
    {
        r_now = (r_now > 0.0f) ? _rc_para.r_state_max : -_rc_para.r_state_max;
    }

    r_idx = _rc_state.r_write_idx & RC_BUF_MASK;
    _rc_state.r_hist[r_idx] = r_now;

    // 相位超前零相位输出：u_rc(k) = kr * Q(z, z^-1) * r(k - N + m)
    delay_out = _rc_state.period_f - (fp32)_rc_para.lead_m;
    q_out = RCApplyQFilter(_rc_state.r_hist, _rc_state.r_write_idx, delay_out);
    ++_rc_state.r_write_idx;

    u_rc = _rc_para.kr * q_out;

    // 软切入斜坡：前 ramp_in_ticks 拍从 0 线性过渡到 1
    if(_rc_para.ramp_in_ticks > 0 && _rc_state.ramp_count < _rc_para.ramp_in_ticks)
    {
        ++_rc_state.ramp_count;
        ramp_scale = (fp32)_rc_state.ramp_count / (fp32)_rc_para.ramp_in_ticks;
        u_rc *= ramp_scale;
    }

    if(fabs(u_rc) > rc_out_max)
    {
        u_rc = (u_rc > 0.0f) ? rc_out_max : -rc_out_max;
    }

    RCWriteDiag(4u, u_rc);
    return u_rc;
}

// 保持阶段合流力控：PID + 并联插入式零相位 RC，统一速度与位移限幅，输出单位为 m
static fp32 ForceHoldCtrl(fp32 f_sensor, fp32 f_ref, fp32 v_max, uint8 ramp_done)
{
    fp32 f_err = f_sensor - f_ref;
    fp32 pid_out;
    fp32 rc_out;
    fp32 u_raw;
    fp32 u_total;
    fp32 d_out;
    fp32 hold_adj_max;
    fp32 rc_out_max;
    fp64 ui_limit;
    uint8 is_saturated = 0;

    hold_adj_max = 0.5f * _force_params.adj_max;
    rc_out_max = _rc_para.out_max_ratio * hold_adj_max;

    // 1. 纯 PID 支路（负责基础稳定、直流与非周期扰动）
    pid_out = _pid_para.kp * f_err
              + (fp32)_pid_para.u_i
              + _pid_para.kd * (f_err - _pid_para.e_last);

    // 2. 并联插入式零相位 RC 支路（负责公转周期力波动）
    //    利用上一拍是否与限幅顶死做抗饱和参考
    if(fabs(_force_state.u_out_last) >= hold_adj_max - 1e-9f)
    {
        is_saturated = 1;
    }
    rc_out = RCCtrlStep(f_err, f_sensor, ramp_done, is_saturated, rc_out_max);

    // 3. 合流后统一单周期速度限幅与总位移限幅
    u_raw = pid_out + rc_out;
    u_total = u_raw;

    d_out = u_total - _force_state.u_out_last;
    if(fabs(d_out) > v_max)
    {
        u_total = _force_state.u_out_last + ((d_out > 0.0f) ? v_max : -v_max);
        is_saturated = 1;
    }
    if(fabs(u_total) > hold_adj_max)
    {
        u_total = (u_total > 0.0f) ? hold_adj_max : -hold_adj_max;
        is_saturated = 1;
    }

    // 4. 更新 PID 状态（总输出未饱和，或误差方向有助于退出饱和时才累加积分）
    _pid_para.e_last = f_err;
    if(is_saturated == 0 || (u_raw > u_total && f_err < 0.0f) || (u_raw < u_total && f_err > 0.0f))
    {
        ui_limit = (fp64)_pid_para.ui_max;
        if(ui_limit > 0.8 * (fp64)hold_adj_max)
        {
            ui_limit = 0.8 * (fp64)hold_adj_max;
        }

        _pid_para.u_i += (fp64)_pid_para.ki * (fp64)f_err;
        if(_pid_para.u_i > ui_limit)
        {
            _pid_para.u_i = ui_limit;
        }
        else if(_pid_para.u_i < -ui_limit)
        {
            _pid_para.u_i = -ui_limit;
        }
    }
    _pid_para.out_last = pid_out;
    _force_state.u_out_last = u_total;

    return u_total;
}




int CtrlPara(fp32 f_target, fp32 contact_threshold, fp32 ramp_step, fp32 max_adjust)
{
    if(flag_init == 0 || p_table == 0)
    {
        return FORCE_CTRL_ERROR;
    }

    if(f_target < 0.0f || contact_threshold <= 0.0f
       || ramp_step <= 0.0f || max_adjust <= 0.0f)
    {
        return FORCE_CTRL_PARAM_ERROR;
    }

    // 新力控段不继承上一段的接触状态和阻抗历史
    CtrlClear();

    _force_params.f_target = f_target;
    _force_params.contact_threshold = contact_threshold;
    _force_params.ramp_step = ramp_step;
    _force_params.adj_max = max_adjust * 1e-6f;

    // 水平标定值与传感器输入均为原始码，这里统一换算为N
    g_tool = (fp32)p_table[FORCE_TABLE_G_TOOL] * FORCE_SENSOR_SCALE;

    // 每次力控段初始化时从 TABLE[440..446] 加载在线调参值
    if(ForceTuneLoadFromTable() != FORCE_CTRL_OK)
    {
        return FORCE_CTRL_PARAM_ERROR;
    }

    return FORCE_CTRL_OK;
}

int ForceWaitCfg(fp32 force_tol, fp32 settle_ms, fp32 timeout_ms)
{
    if(flag_init == 0 || p_table == 0)
    {
        return FORCE_CTRL_ERROR;
    }

    if(!IsFiniteTableVal((TYPE_TABLE)force_tol) || !IsFiniteTableVal((TYPE_TABLE)settle_ms)
       || !IsFiniteTableVal((TYPE_TABLE)timeout_ms))
    {
        return FORCE_CTRL_PARAM_ERROR;
    }

    if(force_tol <= 0.0f || settle_ms < 1.0f || timeout_ms < settle_ms)
    {
        return FORCE_CTRL_PARAM_ERROR;
    }

    _force_state.wait_tol = force_tol;
    _force_state.wait_settle_req = (uint32)(settle_ms + 0.5f);
    _force_state.wait_timeout_req = (uint32)(timeout_ms + 0.5f);
    _force_state.wait_settle_cnt = 0u;
    _force_state.wait_elapsed = 0u;
    _force_state.wait_active = 1u;
    p_table[FORCE_TABLE_WAIT_STATE] = (TYPE_TABLE)FORCE_WAIT_IDLE;

    return FORCE_CTRL_OK;
}

int CtrlClear(void)
{
    _force_params.f_target = 0.0f;
    _force_params.contact_threshold = 0.0f;
    _force_params.ramp_step = 0.0f;
    _force_params.adj_max = 0.0f;

    _force_state.f_ref_effective = 0.0f;
    _force_state.search_pos = 0.0f;
    _force_state.contact_base = 0.0f;
    _force_state.u_out_last = 0.0f;
    _force_state.contact_count = 0;
    _force_state.flag_contacted = 0;
    _force_state.wait_tol = 0.0f;
    _force_state.wait_settle_req = 0u;
    _force_state.wait_timeout_req = 0u;
    _force_state.wait_settle_cnt = 0u;
    _force_state.wait_elapsed = 0u;
    _force_state.wait_active = 0u;

    _impedance_para.e1 = 0.0f;
    _impedance_para.e2 = 0.0f;

    _pid_para.u_i = 0.0;
    _pid_para.e_last = 0.0f;
    _pid_para.out_last = 0.0f;

    memset(&_rc_state, 0, sizeof(_rc_state));
    RCWriteDiag(0u, 0.0f);

    if(p_table != 0)
    {
        p_table[FORCE_TABLE_DIAG_FORCE] = 0.0;
        p_table[FORCE_TABLE_WAIT_STATE] = (TYPE_TABLE)FORCE_WAIT_IDLE;
    }

    ClearAdjustmentOutput();
    return FORCE_CTRL_OK;
}


// 每伺服周期由 BASIC 调用一次：轴5测速、使能判断、AIN 采集、无分支补码转换、1kHz 环形区写入。
// 返回采样计数（BASIC 的 10ms 低频维护据此做断流检测）；模块未初始化返回 -1。
int ForceSample(void)
{
    int32 raw;

    if(flag_init == 0 || p_table == 0)
    {
        return -1;
    }

    // 1kHz 常驻更新公转轴5实测转速到 TABLE(448)，普通段和力控段均可直接读取
    RCUpdateRevSpeed();

    // 使能判断在 C 内完成：TABLE(410)=0 时不采样、计数停，保持断流检测语义。
    // 节点掉线由 BASIC 低频维护的 NODE_STATUS 置 INVALID 拦截，不在此处判断。
    if(p_table[FORCE_TABLE_CFG_BEGIN + FORCE_CFG_ENABLE_OFFSET] == 0.0)
    {
        return (int)stream_count;
    }

    // 与 BASIC 旧逻辑相同的算术回绕：ZMC 按有符号或无符号返回 16 位原始码都正确
    raw = (int32)motionrt_getad(FORCE_AIN_NUM);
    raw = ((raw + 32768) & 0xFFFF) - 32768;
    fz_raw = (fp32)raw;

    // 1kHz 环形区：先写数据、后提交 header，协议不变，Qt 读取链路无需改动
    p_table[FORCE_STREAM_DATA_BEGIN + stream_write_index] = (TYPE_TABLE)raw;
    stream_write_index = (stream_write_index + 1) % FORCE_STREAM_FRAMES;
    ++stream_count;
    p_table[FORCE_STREAM_TABLE_BASE]     = (TYPE_TABLE)stream_count;
    p_table[FORCE_STREAM_TABLE_BASE + 1] = (TYPE_TABLE)stream_write_index;

    return (int)stream_count;
}

// 力输入直接使用 ForceSample 采集的 fz_raw（有符号原始码，本周期同源）
int ForceCtrlMgr(void)
{
    fp32 f_sensor_flt;
    fp32 f_remove_tool;
    fp32 phi;
    fp32 theta;
    fp32 dz_sensor;
    fp32 dz_base;
    uint8 ramp_done;

    if(flag_init == 0 || p_table == 0 || _force_params.adj_max <= 0.0f)
    {
        return FORCE_SENSOR_INVALID;
    }

    // 原始码先统一换算为N；过力保护检查传感器实际承受的力

    // 目前没有加入滤波=====================================================================================
    f_sensor_flt = fz_raw * FORCE_SENSOR_SCALE;
    if(fabs(f_sensor_flt) > FORCE_MAX_FORCE)
    {
        CtrlClear();
        return FORCE_SENSOR_OVERLIMIT;
    }

    // 直接读取虚拟轴 DPOS：轴 6-10 的 UNITS=1，脉冲数与 BASIC 的 DPOS 数值一致；
    // 轴 9/10 单位为角秒，先化度再转弧度。不再经 BASIC 写 TABLE 433-437 中转。
    phi = radians((fp32)motionrt_getpuldpos(9) / 3600.0);
    theta = radians((fp32)motionrt_getpuldpos(10) / 3600.0);

    // 去除随姿态变化的末端工具重力，g_tool为水平放置时的标定值
    f_remove_tool = f_sensor_flt - g_tool * cos(theta);
    p_table[FORCE_TABLE_DIAG_FORCE] = (TYPE_TABLE)f_remove_tool;

    ramp_done = 0u;

    if(_force_state.flag_contacted == 0)
    {
        // 接触搜索阶段：恒速蠕行，不经过阻抗环节。
        // 纯阻抗在恒力误差下只收敛到 f_err/k 的有界位移，无法持续逼近工件，
        // 故搜索阶段直接按固定步长累计位移，直到确认接触。
        _force_state.f_ref_effective = _force_params.contact_threshold;

        // 连续多个周期超过阈值才确认接触，避免瞬时波动误触发
        if(f_remove_tool > _force_params.contact_threshold)
        {
            ++_force_state.contact_count;
        }
        else
        {
            _force_state.contact_count = 0;
        }

        if(_force_state.contact_count >= FORCE_CONTACT_TICKS_REQUIRED)
        {
            _force_state.flag_contacted = 1;

            // 接触瞬间从当前接触力开始加载，避免参考力突变
            _force_state.f_ref_effective = f_remove_tool;

            // 记录接触瞬间基坐标系 Z 向位移作为保持阶段基准，后续直接叠加到基坐标系 Z，
            // 不再随曲面姿态变化参与法向旋转；同时清零力控控制器历史状态，确保切换连续
            _force_state.contact_base = _force_state.search_pos;
            // _impedance_para.e1 = 0.0f;
            // _impedance_para.e2 = 0.0f;
            // _pid_para.u_i = 0.0;
            // _pid_para.e_last = 0.0f;
            // _pid_para.out_last = 0.0f;
        }
        else
        {
            // 负方向向工件靠近（与阻抗环节 f_err<0 时的修正方向一致）
            _force_state.search_pos -= FORCE_V_MAX_SEARCH;
            if(_force_state.search_pos < -_force_params.adj_max)
            {
                _force_state.search_pos = -_force_params.adj_max;
            }
        }
    }
    else
    {
        // 双向斜坡：目标力增大或减小时均限制参考力变化量
        if(_force_state.f_ref_effective < _force_params.f_target)
        {
            _force_state.f_ref_effective += _force_params.ramp_step;
            if(_force_state.f_ref_effective > _force_params.f_target)
            {
                _force_state.f_ref_effective = _force_params.f_target;
            }
        }
        else if(_force_state.f_ref_effective > _force_params.f_target)
        {
            _force_state.f_ref_effective -= _force_params.ramp_step;
            if(_force_state.f_ref_effective < _force_params.f_target)
            {
                _force_state.f_ref_effective = _force_params.f_target;
            }
        }
    }

    // 搜索阶段仅沿基坐标系 -Z 下降（受 adj_max 限幅）；
    // 接触后 contact_base 固定在基坐标系 Z，仅法向力控输出（受 0.5*adj_max 限幅）参与姿态投影
    if(_force_state.flag_contacted == 0)
    {
        dz_base = _force_state.search_pos * 1e6f;
        dz_sensor = 0.0f;
        RCWriteDiag(0u, 0.0f);
    }
    else
    {
        ramp_done = (fabs(_force_state.f_ref_effective - _force_params.f_target) < 1e-3f) ? 1u : 0u;
        dz_base = _force_state.contact_base * 1e6f;
        // dz_sensor = ImpedanceCtrl(f_remove_tool, _force_state.f_ref_effective, FORCE_V_MAX_HOLD);
        dz_sensor = ForceHoldCtrl(f_remove_tool, _force_state.f_ref_effective, FORCE_V_MAX_HOLD, ramp_done) * 1e6f;
    }

    // 接触力达标判定（CMD_FORCE_WAIT_READY 激活时生效）：斜坡完成且实际接触力连续稳态达标
    if(_force_state.wait_active != 0u)
    {
        ++_force_state.wait_elapsed;
        if(_force_state.flag_contacted != 0u && ramp_done != 0u
           && (fp32)fabs((double)(f_remove_tool - _force_params.f_target)) <= _force_state.wait_tol)
        {
            ++_force_state.wait_settle_cnt;
            if(_force_state.wait_settle_cnt >= _force_state.wait_settle_req)
            {
                _force_state.wait_active = 0u;
                p_table[FORCE_TABLE_WAIT_STATE] = (TYPE_TABLE)FORCE_WAIT_READY;
            }
        }
        else
        {
            _force_state.wait_settle_cnt = 0u;
        }

        if(_force_state.wait_active != 0u && _force_state.wait_elapsed >= _force_state.wait_timeout_req)
        {
            _force_state.wait_active = 0u;
            p_table[FORCE_TABLE_WAIT_STATE] = (TYPE_TABLE)FORCE_WAIT_TIMEOUT;
        }
    }

    // 将法向调整量变换到基坐标系，基坐标系 Z 搜索基准直接叠加到 Z 分量，写回BASIC
    p_table[FORCE_TABLE_ADJ_BEGIN] = sin(theta) * cos(phi) * dz_sensor;
    p_table[FORCE_TABLE_ADJ_BEGIN + 1] = sin(theta) * sin(phi) * dz_sensor;
    p_table[FORCE_TABLE_ADJ_BEGIN + 2] = cos(theta) * dz_sensor + dz_base;
    p_table[FORCE_TABLE_ADJ_BEGIN + 3] = 0.0;
    p_table[FORCE_TABLE_ADJ_BEGIN + 4] = 0.0;

    return FORCE_SENSOR_VALID;
}
