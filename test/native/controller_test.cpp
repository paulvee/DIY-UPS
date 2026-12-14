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
                               kBatteryVoltageCalibrationOffsetV) *
                                  kFrontEndGain;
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

    packVoltage = 6.9f;
    tick(707000);
    assert(pinLevels[kBuckEnablePin] == LOW);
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

    // Power returns during shutdown, but the Pi never signals completion.
    pinLevels[kPi3v3SensePin] = HIGH;
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    setBuck(true);
    enterGrace(800000);
    tick(801000);
    tick(802000);
    tick(803000);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    inputVoltage = 12.0f;
    for (uint32_t t = 804000; t <= 809000; t += 1000)
        tick(t);
    tick(1042999);
    assert(state == State::Shutdown);
    assert(pinLevels[kBuckEnablePin] == LOW);
    tick(1043000);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(1044999);
    assert(state == State::Recovery);
    tick(1045000);
    assert(state == State::Idle);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    // The battery floor must enter Recovery even if the sense pin stays high.
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    tick(1100000);
    tick(1101000);
    tick(1102000);
    tick(1103000);
    assert(state == State::Shutdown);
    packVoltage = 6.3f;
    tick(1104000);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(1110000);
    assert(state == State::Recovery);
    inputVoltage = 12.0f;
    for (uint32_t t = 1111000; t <= 1115000; t += 1000)
        tick(t);
    assert(state == State::Recovery);
    tick(1116000);
    assert(state == State::Idle);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    // Timeout arithmetic remains valid when millis() wraps around.
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    const uint32_t shutdownStart = UINT32_MAX - 1000U;
    beginShutdown(shutdownStart);
    tick(shutdownStart + kShutdownWatchdogMs - 1U);
    assert(state == State::Shutdown);
    tick(shutdownStart + kShutdownWatchdogMs);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
}
