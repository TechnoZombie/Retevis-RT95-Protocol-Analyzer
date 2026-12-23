#include <Arduino.h>

#include "application.h"

namespace {
rt95::Application application;
}

void setup() {
    application.setup();
}

void loop() {
    application.loop();
}
