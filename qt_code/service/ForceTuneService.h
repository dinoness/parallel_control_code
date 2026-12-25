#pragma once

#include <QObject>
#include <QVector>

#include "../core/ProtocolConstants.h"
#include "../core/Result.h"
#include "../protocol/ForceTuneProtocol.h"
#include "../zmotion/ZMotionDriver.h"

/// @brief 力控在线调参服务 — 向 UI 提供 TABLE[440..449] 读写接口
class ForceTuneService : public QObject
{
    Q_OBJECT

public:
    explicit ForceTuneService(ZMotionDriver* driver, QObject* parent = nullptr);

    Result readParams(QVector<float>& params, int count = kForceTuneActiveCount);
    Result writeParams(const QVector<float>& params);

private:
    ForceTuneProtocol forceTuneProtocol_;
};
