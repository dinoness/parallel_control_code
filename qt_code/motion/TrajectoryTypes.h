#pragma once

#include <stdint.h>
#include <QMetaType>

#include "../core/ProtocolConstants.h"

struct TrajectoryPoint {
    float cmd;
    float x;
    float y;
    float z;
    float theta;
    float phi;
    float ticks;

    TrajectoryPoint()
        : cmd(0), x(0), y(0), z(0), theta(0), phi(0), ticks(0) {}

    // CTRL 力控段配置。mode 取 kForceModeSearch / kForceModeHold；
    // 普通坐标字段在此记录中按协议复用为力控参数，rampStepN 单位为 N/控制周期。
    static TrajectoryPoint forceConfig(int mode,
                                       float targetForceN,
                                       float contactThresholdN,
                                       float rampStepN,
                                       float maxAdjustUm) {
        TrajectoryPoint p;
        p.cmd = kCmdForceCfg;
        p.x = static_cast<float>(mode);
        p.y = targetForceN;
        p.z = contactThresholdN;
        p.theta = rampStepN;
        p.phi = maxAdjustUm;
        return p;
    }

    static TrajectoryPoint forceOff() {
        TrajectoryPoint p;
        p.cmd = kCmdForceOff;
        return p;
    }

    // CTRL 力控段内等待接触力稳定达到目标值：
    // [32, force_tol_N, settle_ms, timeout_ms, 0, 0, 0]
    static TrajectoryPoint forceWaitReady(float forceTolN,
                                          float settleMs,
                                          float timeoutMs = 30000.0f) {
        TrajectoryPoint p;
        p.cmd = kCmdForceWaitReady;
        p.x = forceTolN;
        p.y = settleMs;
        p.z = timeoutMs;
        return p;
    }

    // CTRL 力控段内原地恒力保持指定时长（ms）：
    // [33, 0, 0, 0, 0, 0, duration_ms]
    static TrajectoryPoint forceHold(float durationMs) {
        TrajectoryPoint p;
        p.cmd = kCmdForceHold;
        p.ticks = durationMs;
        return p;
    }

    // CTRL 轨迹内启动/调速末端工具（普通段与力控段均合法，0 表示该电机不操作）：
    // [40, rev_rpm, rot_rpm, wait_ready, timeout_ms, 0, 0]
    static TrajectoryPoint toolStart(float revolutionRpm,
                                     float rotationRpm,
                                     bool waitReady = false,
                                     float timeoutMs = 10000.0f) {
        TrajectoryPoint p;
        p.cmd = kCmdToolStart;
        p.x = revolutionRpm;
        p.y = rotationRpm;
        p.z = waitReady ? 1.0f : 0.0f;
        p.theta = timeoutMs;
        return p;
    }

    // CTRL 轨迹内停止末端工具（stopMask: 0/3=全停, 1=仅公转, 2=仅自转）：
    // [41, stop_mask, wait_stop, timeout_ms, 0, 0, 0]
    static TrajectoryPoint toolStop(int stopMask = 0,
                                    bool waitStop = false,
                                    float timeoutMs = 5000.0f) {
        TrajectoryPoint p;
        p.cmd = kCmdToolStop;
        p.x = static_cast<float>(stopMask);
        p.y = waitStop ? 1.0f : 0.0f;
        p.z = timeoutMs;
        return p;
    }

    void toArray(float arr[kTrajCmdSize]) const {
        arr[0] = cmd;
        arr[1] = x;
        arr[2] = y;
        arr[3] = z;
        arr[4] = theta;
        arr[5] = phi;
        arr[6] = ticks;
    }

    static TrajectoryPoint fromArray(const float arr[kTrajCmdSize]) {
        TrajectoryPoint p;
        p.cmd = arr[0];
        p.x = arr[1];
        p.y = arr[2];
        p.z = arr[3];
        p.theta = arr[4];
        p.phi = arr[5];
        p.ticks = arr[6];
        return p;
    }
};

Q_DECLARE_METATYPE(TrajectoryPoint)
