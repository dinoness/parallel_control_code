#include "force_control.h"

static TYPE_TABLE *p_table;
static ForceMgrParams _force_params;
static ImpedanceParams _impedance_para;
static ForceCtrlState _force_state;
static PIDParams _pid_para;
static fp32 g_tool;  // 水平标定原始码换算后的力，单位N
static uint8 flag_init;

// 力采集状态：采集、1kHz上传、力控计算三者同周期同源，不经过BASIC中转
static fp32 fz_raw;               // 本周期 Fz 有符号原始码
static uint32 stream_count;       // 高频环形区已提交帧数
static uint32 stream_write_index; // 高频环形区下一帧写入位置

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

// PID，输出单位为m
static fp32 PIDCtrl(fp32 f_sensor, fp32 f_ref, fp32 v_max)
{
    fp32 f_err = f_sensor - f_ref;
    fp32 pid_out = _pid_para.kp * f_err + _pid_para.ki * _pid_para.e_acc + _pid_para.kd * (f_err - _pid_para.e_last);

    fp32 d_out = pid_out - _pid_para.out_last;
    if(fabs(d_out) > v_max)
    {
        pid_out = _pid_para.out_last + ((d_out > 0.0f) ? v_max : -v_max);
    }
    fp32 pid_adj_max = 0.5f * _force_params.adj_max;
    if(fabs(pid_out) > pid_adj_max)
    {
        pid_out = (pid_out > 0.0f) ? pid_adj_max : -pid_adj_max;
    }

    _pid_para.e_last = f_err;
    _pid_para.e_acc = _pid_para.e_acc + f_err;
    if(fabs(_pid_para.e_acc) > _pid_para.ei_max)
    {
        _pid_para.e_acc = (_pid_para.e_acc > 0.0f) ? _pid_para.ei_max : -_pid_para.ei_max;
    }
    _pid_para.out_last = pid_out;

    return  pid_out;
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

    // 固定阻抗参数
    _impedance_para.m = 0.0f;
    _impedance_para.b = 38500.0f;
    _impedance_para.k = 5500.0f;
    _impedance_para.T = 0.001f;

    // pid参数
    // d=15抛光头，kp=5e-5f,ki=5e-7f,kd=5e-8f
    // d=10抛光头，kp=1e-4f,ki=1.2e-6f,kd=0，未整定
    _pid_para.kp = 5e-5f;     
    _pid_para.ki = 5e-7f;
    _pid_para.kd = 5e-8f;
    _pid_para.ei_max = 500;

    // 缓存离散公式系数，周期计算中不再重复求幂和除法
    den = _impedance_para.m + _impedance_para.T * _impedance_para.b
          + _impedance_para.T * _impedance_para.T * _impedance_para.k;
    _impedance_para.c_f = _impedance_para.T * _impedance_para.T / den;
    _impedance_para.c_e1 = (_impedance_para.T * _impedance_para.b + 2.0f * _impedance_para.m) / den;
    _impedance_para.c_e2 = _impedance_para.m / den;

    flag_init = 1;
    CtrlClear();
    return FORCE_CTRL_OK;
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
    _force_state.contact_count = 0;
    _force_state.flag_contacted = 0;

    _impedance_para.e1 = 0.0f;
    _impedance_para.e2 = 0.0f;

    _pid_para.e_acc = 0.0f;
    _pid_para.e_last = 0.0f;
    _pid_para.out_last = 0.0f;

    ClearAdjustmentOutput();
    return FORCE_CTRL_OK;
}


// 每伺服周期由 BASIC 调用一次：使能判断、AIN 采集、无分支补码转换、1kHz 环形区写入。
// 返回采样计数（BASIC 的 10ms 低频维护据此做断流检测）；模块未初始化返回 -1。
int ForceSample(void)
{
    int32 raw;

    if(flag_init == 0 || p_table == 0)
    {
        return -1;
    }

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
            // _pid_para.e_acc = 0.0f;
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
    }
    else
    {
        dz_base = _force_state.contact_base * 1e6f;
        // dz_sensor = ImpedanceCtrl(f_remove_tool, _force_state.f_ref_effective, FORCE_V_MAX_HOLD);
        dz_sensor = PIDCtrl(f_remove_tool, _force_state.f_ref_effective, FORCE_V_MAX_HOLD) * 1e6f;
    }

    // 将法向调整量变换到基坐标系，基坐标系 Z 搜索基准直接叠加到 Z 分量，写回BASIC
    p_table[FORCE_TABLE_ADJ_BEGIN] = sin(theta) * cos(phi) * dz_sensor;
    p_table[FORCE_TABLE_ADJ_BEGIN + 1] = sin(theta) * sin(phi) * dz_sensor;
    p_table[FORCE_TABLE_ADJ_BEGIN + 2] = cos(theta) * dz_sensor + dz_base;
    p_table[FORCE_TABLE_ADJ_BEGIN + 3] = 0.0;
    p_table[FORCE_TABLE_ADJ_BEGIN + 4] = 0.0;

    return FORCE_SENSOR_VALID;
}
