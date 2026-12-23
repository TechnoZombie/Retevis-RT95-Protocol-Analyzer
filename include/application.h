#pragma once

#include "capture.h"
#include "display.h"
#include "power.h"
#include "serial_commands.h"

namespace rt95 {

class Application {
public:
    void setup();
    void loop();

private:
    CaptureController capture_;
    Display display_;
    PowerController power_;
    SerialCommands commands_;

    const char* systemStatus_ = "BOOTING";
    char lastError_[24] = "NONE";
    bool receiverErrorReported_ = false;
    uint32_t reportedDropped_ = 0;
};

} // namespace rt95
