#pragma once
#include <cstdint>
// 64 MHz from HSI16, USB from HSI48 trimmed by the USB frames, 1 ms SysTick.
void ClockInit();
uint32_t Millis();
uint32_t Micros();
