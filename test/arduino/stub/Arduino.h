/* Host stub of the Arduino API: just enough for uCtrl din/dout/ain/link on the
 * uLink bus simulator. Time is the simulated bus time. */
#ifndef ARDUINO_STUB_H
#define ARDUINO_STUB_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "ulink_sim.h"

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define FALLING 2
#define RISING 3
#define MSBFIRST 1
#define SPI_MODE0 0

extern ulink_sim_bus_t *stub_bus;
extern int stub_irq_pin;
extern int stub_pin_level[64];

static inline uint32_t micros() { return (uint32_t)stub_bus->now_us; }
static inline uint32_t millis() { return (uint32_t)(stub_bus->now_us / 1000); }
static inline void delay(uint32_t ms) { ulink_sim_run(stub_bus, ms * 1000); }
/* each test defines the pin functions */
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t level);
int digitalRead(uint8_t pin);
int analogRead(uint8_t pin);
#define bitRead(v, b) (((v) >> (b)) & 0x01)
/* one pin interrupt: SYNC on an expander */
extern void (*stub_isr)();
#define digitalPinToInterrupt(p) (p)
static inline void attachInterrupt(int, void (*f)(), int) { stub_isr = f; }
static inline void detachInterrupt(int) { stub_isr = nullptr; }
static inline void noInterrupts() {}
static inline void interrupts() {}
#endif
