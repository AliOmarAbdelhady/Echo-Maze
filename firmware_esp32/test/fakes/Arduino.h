#ifndef ECHOMAZE_TEST_ARDUINO_H
#define ECHOMAZE_TEST_ARDUINO_H

#include <stdint.h>

#define IRAM_ATTR
#define INPUT 0
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define CHANGE 3

int digitalPinToInterrupt(int pin);
void attachInterruptArg(int pin, void (*handler)(void *), void *arg, int mode);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
void delayMicroseconds(uint32_t us);

#endif
