' ================================================================
' tool_mgr.bas - 末端工具独立控制
' 公转：EtherCAT轴5，ATYPE=66，使用DAC连续调速，DAC=0停止。
' 自转：OUT0硬件PWM脉冲，OUT4方向，OUT5使能，3200脉冲/转。
' ================================================================

GLOBAL SUB TOOL_HANDLE_EVENT(current_state, cur_event)
    LOCAL can_start

    ' 回零、错误和急停状态禁止启动；停止事件始终允许执行。
    can_start = 0
    IF current_state = SYS_SERVO_READY OR current_state = SYS_READY OR current_state = SYS_ROBOT_MODE OR current_state = SYS_RUNNING OR current_state = SYS_PAUSED THEN
        can_start = 1
    ENDIF

    IF cur_event = EVENT_REVOLUTION_START THEN
        IF can_start = 0 THEN
            MODBUS_REG(REG_CMD_ERROR) = ERR_SYSTEM_NOT_READY
            PRINT "[TOOL] 当前状态禁止启动公转电机"
            RETURN
        ENDIF
        TOOL_REVOLUTION_START()
    ELSEIF cur_event = EVENT_REVOLUTION_STOP THEN
        TOOL_REVOLUTION_STOP()
    ELSEIF cur_event = EVENT_ROTATION_START THEN
        IF can_start = 0 THEN
            MODBUS_REG(REG_CMD_ERROR) = ERR_SYSTEM_NOT_READY
            PRINT "[TOOL] 当前状态禁止启动自转电机"
            RETURN
        ENDIF
        TOOL_ROTATION_START()
    ELSEIF cur_event = EVENT_ROTATION_STOP THEN
        TOOL_ROTATION_STOP()
    ELSEIF cur_event = EVENT_TOOL_BOTH_START THEN
        IF can_start = 0 THEN
            MODBUS_REG(REG_CMD_ERROR) = ERR_SYSTEM_NOT_READY
            PRINT "[TOOL] 当前状态禁止共同启动电机"
            RETURN
        ENDIF
        TOOL_REVOLUTION_START()
        TOOL_ROTATION_START()
    ELSEIF cur_event = EVENT_TOOL_BOTH_STOP THEN
        TOOL_REVOLUTION_STOP()
        TOOL_ROTATION_STOP()
    ENDIF
END SUB


GLOBAL SUB TOOL_REVOLUTION_START()
    LOCAL target_rpm

    target_rpm = TABLE(TABLE_REVOLUTION_SPEED)
    IF target_rpm = 0 OR ABS(target_rpm) > MAX_TOOL_SPEED_RPM THEN
        MODBUS_REG(REG_CMD_ERROR) = ERR_TOOL_SPEED_INVALID
        PRINT "[TOOL] 公转转速非法，要求非零且绝对值不超过", MAX_TOOL_SPEED_RPM
        RETURN
    ENDIF

    revolution_speed_rpm = target_rpm
    BASE(TOOL_REVOLUTION_AXIS)
    ' 保留正负号以控制方向；EtherCAT速度模式的DAC单位为脉冲数/秒。
    DAC = revolution_speed_rpm * TOOL_DAC_PER_RPM
    BASE(0,1,2,3,4)  ' 恢复机器人轴组，避免影响主循环中的轴级指令
    revolution_running = 1
    MODBUS_REG(REG_CMD_ERROR) = ERR_OK
    PRINT "[TOOL] 公转启动/调速，rpm =", revolution_speed_rpm, "DAC =", revolution_speed_rpm * TOOL_DAC_PER_RPM
END SUB


GLOBAL SUB TOOL_REVOLUTION_STOP()
    BASE(TOOL_REVOLUTION_AXIS)
    DAC = 0
    BASE(0,1,2,3,4)  ' 工具停止不影响机器人轴组
    TABLE(TABLE_REVOLUTION_SPEED) = 0  ' 清零目标转速，便于 C 侧 RC 门控 1 立即退出
    revolution_speed_rpm = 0
    revolution_running = 0
    PRINT "[TOOL] 公转停止"
END SUB


GLOBAL SUB TOOL_ROTATION_INIT()
    ' 上电先屏蔽输出，再配置合法的PWM初始频率；频率不能写0。
    STOPTASK TASK_TOOL_ROT
    OP(TOOL_ROT_PULSE_OUT, OFF)
    OP(TOOL_ROT_DIR_OUT, OFF)
    OP(TOOL_ROT_ENABLE_OUT, OFF)
    ' OUT0与AXIS6复用；ATYPE=3为编码器轴，设为0才能作为普通PWM输出。
    ATYPE(TOOL_ROT_AUX_AXIS) = 0
    PWM_DUTY(TOOL_ROT_PULSE_OUT) = 0
    PWM_FREQ(TOOL_ROT_PULSE_OUT) = 10.0 * TOOL_ROT_PULSES_PER_REV / 60.0
    rotation_speed_rpm = 0
    rotation_target_rpm = 0
    rotation_running = 0
    PRINT "[TOOL] 自转PWM初始化完成：OUT0脉冲，OUT4方向，OUT5使能"
END SUB


' 自转启动与梯度加速独立任务（运行在 TASK_TOOL_ROT，达到目标转速后自动退出释放）
GLOBAL SUB TOOL_ROTATION_RAMP_TASK()
    LOCAL target_dir
    LOCAL target_freq

    ' 首次启动或反转重启：先使能与建立方向，再从低速起步输出PWM
    IF rotation_running = 0 THEN
        target_dir = OFF
        IF rotation_target_rpm > 0 THEN
            target_dir = ON
        ENDIF

        OP(TOOL_ROT_ENABLE_OUT, ON)
        DELAY(TOOL_ROT_ENABLE_MS)
        OP(TOOL_ROT_DIR_OUT, target_dir)
        DELAY(TOOL_ROT_DIR_MS)

        rotation_speed_rpm = TOOL_ROT_START_RPM
        IF rotation_target_rpm < 0 THEN
            rotation_speed_rpm = -TOOL_ROT_START_RPM
        ENDIF
        IF ABS(rotation_target_rpm) < TOOL_ROT_START_RPM THEN
            rotation_speed_rpm = rotation_target_rpm
        ENDIF

        target_freq = ABS(rotation_speed_rpm) * TOOL_ROT_PULSES_PER_REV / 60.0
        PWM_FREQ(TOOL_ROT_PULSE_OUT) = target_freq
        PWM_DUTY(TOOL_ROT_PULSE_OUT) = TOOL_ROT_PWM_DUTY
        rotation_running = 1
        PRINT "[TOOL] 自转启动，目标rpm =", rotation_target_rpm, "当前rpm =", rotation_speed_rpm, "PWM频率Hz =", target_freq
    ENDIF

    ' 梯度逼近目标转速，到达后退出循环并自动释放 TASK_TOOL_ROT
    WHILE rotation_running <> 0 AND rotation_speed_rpm <> rotation_target_rpm
        DELAY(TOOL_ROT_RAMP_MS)
        IF rotation_running = 0 THEN
            RETURN
        ENDIF

        IF rotation_speed_rpm < rotation_target_rpm THEN
            rotation_speed_rpm = rotation_speed_rpm + TOOL_ROT_RAMP_STEP
            IF rotation_speed_rpm > rotation_target_rpm THEN
                rotation_speed_rpm = rotation_target_rpm
            ENDIF
        ELSE
            rotation_speed_rpm = rotation_speed_rpm - TOOL_ROT_RAMP_STEP
            IF rotation_speed_rpm < rotation_target_rpm THEN
                rotation_speed_rpm = rotation_target_rpm
            ENDIF
        ENDIF

        PWM_FREQ(TOOL_ROT_PULSE_OUT) = ABS(rotation_speed_rpm) * TOOL_ROT_PULSES_PER_REV / 60.0
        PRINT "[TOOL] 自转梯度，当前rpm =", rotation_speed_rpm
    WEND
END SUB


GLOBAL SUB TOOL_ROTATION_START()
    LOCAL target_rpm

    target_rpm = TABLE(TABLE_ROTATION_SPEED)
    IF target_rpm = 0 OR ABS(target_rpm) > MAX_TOOL_SPEED_RPM THEN
        MODBUS_REG(REG_CMD_ERROR) = ERR_TOOL_SPEED_INVALID
        PRINT "[TOOL] 自转转速非法，要求非零且绝对值不超过", MAX_TOOL_SPEED_RPM
        RETURN
    ENDIF

    ' 先终止可能仍在运行的旧自转加速任务（不关断已有硬件PWM）
    STOPTASK TASK_TOOL_ROT
    rotation_target_rpm = target_rpm

    ' 反转时先关断PWM并标记需要重新起步；同向运行中则保持PWM直接续接梯度
    IF rotation_running <> 0 THEN
        IF (rotation_speed_rpm > 0 AND target_rpm < 0) OR (rotation_speed_rpm < 0 AND target_rpm > 0) THEN
            PWM_DUTY(TOOL_ROT_PULSE_OUT) = 0
            OP(TOOL_ROT_PULSE_OUT, OFF)
            rotation_speed_rpm = 0
            rotation_running = 0
        ENDIF
    ENDIF

    MODBUS_REG(REG_CMD_ERROR) = ERR_OK

    ' 已在同向目标转速运行时无需再次拉起任务
    IF rotation_running <> 0 AND rotation_speed_rpm = rotation_target_rpm THEN
        PRINT "[TOOL] 自转已在目标转速运行，rpm =", rotation_speed_rpm
        RETURN
    ENDIF

    RUNTASK TASK_TOOL_ROT, TOOL_ROTATION_RAMP_TASK()
END SUB


GLOBAL SUB TOOL_ROTATION_STOP()
    ' 先终止自转启动/加速任务，防止竞争写PWM与状态变量
    STOPTASK TASK_TOOL_ROT
    ' PWM只能通过占空比为0关闭，不能将PWM频率设为0。
    PWM_DUTY(TOOL_ROT_PULSE_OUT) = 0
    OP(TOOL_ROT_PULSE_OUT, OFF)
    OP(TOOL_ROT_DIR_OUT, OFF)
    OP(TOOL_ROT_ENABLE_OUT, OFF)
    rotation_speed_rpm = 0
    rotation_target_rpm = 0
    rotation_running = 0
    PRINT "[TOOL] 自转停止"
END SUB


' 由主循环处理 CTRL 轨迹下发的工具启停请求，避免在 1kHz 周期中断中切换 BASE 或调用 RUNTASK/DELAY
GLOBAL SUB TOOL_HANDLE_CTRL_REQ()
    LOCAL req, err

    req = ctrl_tool_req
    ctrl_tool_req = 0
    err = ERR_OK

    IF req = 1 THEN
        ' 先原子校验两个目标转速，避免单轴已启动另一轴非法
        IF ABS(ctrl_tool_rev_cmd) > MAX_TOOL_SPEED_RPM OR ABS(ctrl_tool_rot_cmd) > MAX_TOOL_SPEED_RPM THEN
            err = ERR_TOOL_SPEED_INVALID
        ELSE
            IF ctrl_tool_rev_cmd <> 0 THEN
                TABLE(TABLE_REVOLUTION_SPEED) = ctrl_tool_rev_cmd
                TOOL_REVOLUTION_START()
            ENDIF
            IF ctrl_tool_rot_cmd <> 0 THEN
                TABLE(TABLE_ROTATION_SPEED) = ctrl_tool_rot_cmd
                TOOL_ROTATION_START()
            ENDIF
        ENDIF
    ELSEIF req = 2 THEN
        IF ctrl_tool_stop_mask = 0 OR ctrl_tool_stop_mask = 3 THEN
            TOOL_ALL_STOP()
        ELSEIF ctrl_tool_stop_mask = 1 THEN
            TOOL_REVOLUTION_STOP()
        ELSEIF ctrl_tool_stop_mask = 2 THEN
            TOOL_ROTATION_STOP()
        ELSE
            err = ERR_FORCE_PARAM_INVALID
        ENDIF
    ENDIF

    ctrl_tool_err = err
    ctrl_tool_ack = 1
END SUB


GLOBAL SUB TOOL_CAN_HOME()
    IF revolution_running <> 0 OR rotation_running <> 0 THEN
        RETURN 0
    ENDIF
    RETURN 1
END SUB


GLOBAL SUB TOOL_ALL_STOP()
    TOOL_REVOLUTION_STOP()
    TOOL_ROTATION_STOP()
END SUB
