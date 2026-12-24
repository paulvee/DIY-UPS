#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

constexpr int HIGH = 1;
constexpr int LOW = 0;
constexpr int INPUT = 0;
constexpr int OUTPUT = 1;
constexpr int INPUT_PULLUP = 2;
constexpr int INPUT_PULLDOWN = 3;
constexpr int OUTPUT_OPEN_DRAIN = 4;
constexpr int RISING = 1;
constexpr int FALLING = 2;
constexpr int ADC_0db = 0;

#define IRAM_ATTR
struct portMUX_TYPE {};
#define portMUX_INITIALIZER_UNLOCKED {}
inline void portENTER_CRITICAL(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL(portMUX_TYPE *) {}
inline void portENTER_CRITICAL_ISR(portMUX_TYPE *) {}
inline void portEXIT_CRITICAL_ISR(portMUX_TYPE *) {}

struct FakeSerial
{
    std::string output;
    void begin(unsigned long) {}
    void println(const char *) {}
    void println() {}
    void print(const char *) {}
    template <typename... Args>
    void printf(const char *format, Args... args)
    {
        char buffer[256];
        std::snprintf(buffer, sizeof(buffer), format, args...);
        output += buffer;
    }
    explicit operator bool() const { return true; }
};

extern FakeSerial Serial;
void delay(unsigned long ms);
uint32_t millis();
uint32_t analogReadMilliVolts(int pin);
void analogReadResolution(int bits);
void analogSetPinAttenuation(int pin, int attenuation);
void pinMode(int pin, int mode);
void digitalWrite(int pin, int value);
int digitalRead(int pin);
int digitalPinToInterrupt(int pin);
void attachInterrupt(int pin, void (*handler)(), int mode);
