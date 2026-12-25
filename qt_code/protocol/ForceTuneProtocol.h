#pragma once

#include <QVector>

#include "../core/ProtocolConstants.h"
#include "../core/Result.h"
#include "../zmotion/ZMotionDriver.h"

/// @brief 力控在线调参协议 — 批量读写 TABLE[440..449]（预留 10 槽，当前启用前 7 槽）
///
/// 协议层与具体参数语义解耦，C 侧更换槽位绑定时无需修改本类。
class ForceTuneProtocol
{
public:
    explicit ForceTuneProtocol(ZMotionDriver* driver);

    /// @brief 从控制器 TABLE 批量读取在线调参值
    Result readParams(QVector<float>& params, int count = kForceTuneActiveCount);

    /// @brief 校验系统状态后批量写入 TABLE 并回读确认
    Result writeParams(const QVector<float>& params);

private:
    ZMotionDriver* driver_;
};
