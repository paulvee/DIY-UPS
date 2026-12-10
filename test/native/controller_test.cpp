#include <cassert>
#include <cmath>
#include <cstdint>

#include "../../src/main.cpp"

FakeSerial Serial;
static uint32_t clockMs = 0;
static float inputVoltage = 12.0f;
static float packVoltage = 8.0f;
static int pinLevels[64] = {};
static int pinReads[64] = {};

void delay(unsigned long) {}
uint32_t millis() { return clockMs; }
uint32_t analogReadMilliVolts(int pin)
{
    const float volts = pin == kMains_ADC_Pin
                            ? inputVoltage * kMainsDividerBottomOhms /
                                  (kMainsDividerTopOhms + kMainsDividerBottomOhms)
                            : (packVoltage - kFrontEndOffsetV -
                               kBatteryVoltageCalibrationOffsetV) * kFrontEndGain;
    return static_cast<uint32_t>(std::lround(volts * 1000.0f));
}
void analogReadResolution(int) {}
void analogSetPinAttenuation(int, int) {}
void pinMode(int, int) {}
void digitalWrite(int pin, int value) { pinLevels[pin] = value; }
int digitalRead(int pin)
{
    ++pinReads[pin];
    return pinLevels[pin];
}

static void tick(uint32_t now)
{
    clockMs = now;
    updateController(now);
}

int main()
{
    pinLevels[kPi3v3SensePin] = HIGH;
    setup();

    inputVoltage = 9.0f;
    tick(0);
    tick(6000);
    assert(state == State::BootWaitForPower);
    inputVoltage = 12.0f;
    for (uint32_t t = 7000; t <= 12000; t += 1000)
        tick(t);
    assert(state == State::StartupFlash);
    for (uint32_t t = 13000; t <= 18000; t += 1000)
        tick(t);
    assert(state == State::Idle);

    inputVoltage = 9.0f;
    tick(19000);
    assert(state == State::Grace);
    inputVoltage = 12.0f;
    for (uint32_t t = 20000; t <= 24000; t += 1000)
        tick(t);
    assert(state == State::Grace);
    inputVoltage = 9.0f;
    tick(25000);
    inputVoltage = 12.0f;
    for (uint32_t t = 26000; t <= 30000; t += 1000)
        tick(t);
    assert(state == State::Grace);
    tick(31000);
    assert(state == State::Idle);
    inputVoltage = 9.0f;
    tick(32000);
    assert(state == State::Grace);
    inputVoltage = 0.0f;
    for (uint32_t t = 33000; t <= 700000; t += 1000)
        tick(t);
    assert(state == State::Grace);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    packVoltage = 6.9f;
    tick(701000);
    tick(702000);
    assert(state == State::Grace);
    packVoltage = 8.0f;
    tick(703000);
    packVoltage = 6.9f;
    tick(704000);
    tick(705000);
    assert(state == State::Grace);
    tick(706000);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == HIGH);

    packVoltage = 6.3f;
    tick(707000);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    packVoltage = 8.0f;

    inputVoltage = 12.0f;
    for (uint32_t t = 708000; t <= 712000; t += 1000)
        tick(t);
    pinLevels[kPi3v3SensePin] = LOW;
    tick(713000);
    assert(state == State::Recovery);
    tick(714000);
    assert(state == State::Recovery);
    inputVoltage = 9.0f;
    tick(715000);
    assert(state == State::Recovery);
    inputVoltage = 12.0f;
    for (uint32_t t = 716000; t <= 720000; t += 1000)
        tick(t);
    assert(state == State::Recovery);
    tick(721000);
    assert(state == State::Idle);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    inputVoltage = 0.0f;
    packVoltage = 6.3f;
    tick(722000);
    tick(723000);
    tick(724000);
    assert(state == State::Grace);
    tick(725000);
    assert(state == State::Shutdown);
    tick(726000);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinReads[4] == 0);
}
