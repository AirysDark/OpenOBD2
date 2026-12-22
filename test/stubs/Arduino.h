#ifndef OPENOBD2_TEST_ARDUINO_H
#define OPENOBD2_TEST_ARDUINO_H
#include <stdint.h>
#define OUTPUT 1
#define LOW 0
#define HIGH 1
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t level);
uint32_t millis();
void delay(uint32_t durationMs);
void delayMicroseconds(uint32_t durationUs);
#endif
