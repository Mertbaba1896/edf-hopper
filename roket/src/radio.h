// Kumandayla ESP-NOW üzerinden haberleşme (Wi-Fi ağı gerekmez).
#pragma once
#include <Arduino.h>
#include "protocol.h"

namespace radio {
bool begin();
// Son geçerli paketi verir. Hiç paket gelmediyse false.
bool latest(ControlPacket* out, uint32_t* age_ms);
void sendStatus(const StatusPacket& st);
}  // namespace radio
