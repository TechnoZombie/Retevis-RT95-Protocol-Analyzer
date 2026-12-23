#pragma once

#include "capture.h"
#include "power.h"

namespace rt95 {

class SerialCommands {
public:
    void process(CaptureController& capture,
                 PowerController& power,
                 Display& display,
                 const char* systemStatus);
};

} // namespace rt95
