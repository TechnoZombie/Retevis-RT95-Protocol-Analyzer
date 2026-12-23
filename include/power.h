#pragma once

#include "capture.h"
#include "display.h"

namespace rt95 {

class PowerController {
public:
    void begin();
    void update(CaptureController& capture, Display& display);
    void enterDeepSleep(CaptureController& capture, Display& display);

private:
    bool buttonArmed_ = false;
    bool buttonPressed_ = false;
    uint32_t buttonPressStartMs_ = 0;
};

} // namespace rt95
