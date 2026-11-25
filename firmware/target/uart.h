#pragma once
#include <cstddef>
// USART2 on PA2/PA3, the ST-LINK's virtual COM port: 230400 8N1.
void UartInit();
// -1: nothing received.
int UartRead();
// How many bytes found space.
size_t UartWrite(const char* data, size_t size);
