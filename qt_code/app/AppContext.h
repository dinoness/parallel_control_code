#pragma once

#include "zmotion/ZMotionDriver.h"
#include "protocol/CommandProtocol.h"
#include "protocol/ControllerInfoProtocol.h"
#include "protocol/ControllerProtocol.h"
#include "protocol/TraceProtocol.h"
#include "service/ConnectionService.h"
#include "service/ControllerInfoService.h"
#include "service/ForceTuneService.h"
#include "service/MotionService.h"
#include "service/ToolService.h"
#include "service/TrajectoryService.h"

class AppContext
{
public:
    AppContext();

    ZMotionDriver* driver();
    ControllerProtocol* protocol();
    CommandProtocol* commandProtocol();
    TraceProtocol* traceProtocol();
    ControllerInfoProtocol* controllerInfoProtocol();
    ConnectionService* connectionService();
    MotionService* motionService();
    ToolService* toolService();
    ForceTuneService* forceTuneService();
    TrajectoryService* trajectoryService();
    ControllerInfoService* controllerInfoService();

private:
    ZMotionDriver driver_;
    ControllerProtocol protocol_;
    CommandProtocol commandProtocol_;
    TraceProtocol traceProtocol_;
    ControllerInfoProtocol controllerInfoProtocol_;
    ConnectionService connectionService_;
    ToolService toolService_;
    ForceTuneService forceTuneService_;
    MotionService motionService_;
    TrajectoryService trajectoryService_;
    ControllerInfoService controllerInfoService_;
};
