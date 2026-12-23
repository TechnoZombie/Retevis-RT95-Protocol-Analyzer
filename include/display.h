#pragma once

#include <cstddef>
#include "capture.h"

namespace rt95 {

class Display {
public:
    void begin();
    void update(const CaptureStatus& captureStatus,
                const char* systemStatus,
                const char* lastError);
    void powerSave();
    bool ready() const;

private:
    bool ready_ = false;
    uint32_t lastUpdateMs_ = 0;
};

} // namespace rt95
