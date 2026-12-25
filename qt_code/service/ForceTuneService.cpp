#include "ForceTuneService.h"

ForceTuneService::ForceTuneService(ZMotionDriver* driver, QObject* parent)
    : QObject(parent)
    , forceTuneProtocol_(driver)
{
}

Result ForceTuneService::readParams(QVector<float>& params, int count)
{
    return forceTuneProtocol_.readParams(params, count);
}

Result ForceTuneService::writeParams(const QVector<float>& params)
{
    return forceTuneProtocol_.writeParams(params);
}
