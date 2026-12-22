#include <cassert>
#include <cstdint>

#define UPS_SHUTDOWN_SIGNAL_TEST 1
#include "../../src/shutdown_signal_test.cpp"

FakeSerial Serial;
static int pinLevels[64] = {};
static int pinModes[64] = {};
static void (*interruptHandlers[64])() = {};
static int interruptModes[64] = {};

void delay(unsigned long) {}
uint32_t millis() { return 0; }
void pinMode(int pin, int mode) { pinModes[pin] = mode; }
int digitalRead(int pin) { return pinLevels[pin]; }
int digitalPinToInterrupt(int pin) { return pin; }
void attachInterrupt(int pin, void (*handler)(), int mode)
{
    interruptHandlers[pin] = handler;
    interruptModes[pin] = mode;
}

int main()
{
    setup();
    assert(pinModes[kRequestPin] == INPUT);
    assert(pinModes[kShutdownOkPin] == INPUT_PULLDOWN);
    assert(interruptModes[kRequestPin] == FALLING);
    assert(interruptModes[kShutdownOkPin] == RISING);

    interruptHandlers[kShutdownOkPin]();
    assert(ignoredCount == 1 && acceptedCount == 0 && !armed);
    interruptHandlers[kRequestPin]();
    assert(requestCount == 1 && armed);
    // The request can be released before confirmation arrives.
    pinLevels[kRequestPin] = HIGH;
    interruptHandlers[kShutdownOkPin]();
    assert(acceptedCount == 1 && !armed);
    interruptHandlers[kShutdownOkPin]();
    assert(ignoredCount == 2 && acceptedCount == 1);
    interruptHandlers[kRequestPin]();
    interruptHandlers[kShutdownOkPin]();
    assert(requestCount == 2 && acceptedCount == 2 && !armed);
    loop();
}
