#include "ForceTuneProtocol.h"

#include <algorithm>
#include <cmath>

ForceTuneProtocol::ForceTuneProtocol(ZMotionDriver* driver)
    : driver_(driver)
{
}

Result ForceTuneProtocol::readParams(QVector<float>& params, int count)
{
    params.clear();

    if (driver_ == nullptr) {
        return Result::fail(3911, "ZMotionDriver 未初始化");
    }
    if (!driver_->isOpen()) {
        return Result::fail(3912, "控制器未连接");
    }
    if (count < 1 || count > kForceTuneTableCapacity) {
        return Result::fail(3913,
            QString("调参读取数量非法: %1 (允许 1~%2)")
                .arg(count).arg(kForceTuneTableCapacity));
    }

    QVector<float> raw;
    Result ret = driver_->getTable(kForceTuneTableBase, count, raw);
    if (!ret.ok) return ret;

    if (raw.size() < count) {
        return Result::fail(3914,
            QString("TABLE(%1) 返回数据不足: 期望=%2 实际=%3")
                .arg(kForceTuneTableBase).arg(count).arg(raw.size()));
    }

    params = raw.mid(0, count);
    return Result::success();
}

Result ForceTuneProtocol::writeParams(const QVector<float>& params)
{
    if (driver_ == nullptr) {
        return Result::fail(3911, "ZMotionDriver 未初始化");
    }
    if (!driver_->isOpen()) {
        return Result::fail(3912, "控制器未连接");
    }

    const int count = params.size();
    if (count < 1 || count > kForceTuneTableCapacity) {
        return Result::fail(3913,
            QString("调参写入数量非法: %1 (允许 1~%2)")
                .arg(count).arg(kForceTuneTableCapacity));
    }

    for (int i = 0; i < count; ++i) {
        if (!std::isfinite(params[i])) {
            return Result::fail(3915,
                QString("Para%1 为非法浮点数 (NaN/Inf)").arg(i + 1));
        }
    }

    // 状态校验：仅在空闲/待命状态允许更新调参，禁止在运行、暂停、回零、错误或急停态下写入
    uint16_t sysState = 0;
    Result ret = driver_->readModbusReg(kRegSystemState, sysState);
    if (!ret.ok) return ret;

    const bool canUpdate = (sysState == kSysServoReady
                            || sysState == kSysReady
                            || sysState == kSysRobotMode);
    if (!canUpdate) {
        return Result::fail(3916,
            QString("当前系统状态不允许更新调参 (当前=%1)，请先停止运动并确保无故障")
                .arg(sysState));
    }

    // 一次批量写入，保证多槽位同步更新
    ret = driver_->setTable(kForceTuneTableBase, count, params.constData());
    if (!ret.ok) return ret;

    // 回读校验，确认写入值已准确落入控制器 TABLE
    QVector<float> readback;
    ret = driver_->getTable(kForceTuneTableBase, count, readback);
    if (!ret.ok) return ret;

    if (readback.size() < count) {
        return Result::fail(3914,
            QString("调参回读数据不足: 期望=%1 实际=%2")
                .arg(count).arg(readback.size()));
    }

    for (int i = 0; i < count; ++i) {
        const float expected = params[i];
        const float actual = readback[i];
        // ZAux_Direct_GetTable 为 ASCII 4 位小数精度（0.0001），回读容差需覆盖该舍入误差
        const float tol = std::max(1.5e-4f, 1e-5f * std::fabs(expected));
        if (!std::isfinite(actual) || std::fabs(actual - expected) > tol) {
            return Result::fail(3917,
                QString("TABLE(%1) 回读校验不一致: 写入=%2 读回=%3")
                    .arg(kForceTuneTableBase + i)
                    .arg(QString::number(expected, 'g', 7))
                    .arg(QString::number(actual, 'g', 7)));
        }
    }

    return Result::success();
}
