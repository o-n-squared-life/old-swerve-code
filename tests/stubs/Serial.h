#pragma once
#include <Arduino.h>

struct Uart : HardwareSerial {
 Uart(int, int) {}
};
