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
static int pinModes[64] = {};
static void (*interruptHandlers[64])() = {};
static int interruptModes[64] = {};
static bool requestLineHigh = false;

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
void pinMode(int pin, int mode) { pinModes[pin] = mode; }
void digitalWrite(int pin, int value) { pinLevels[pin] = value; }
int digitalRead(int pin)
{
    ++pinReads[pin];
    if (pin == kRequestShutdownPin)
        return pinLevels[pin] == HIGH && requestLineHigh ? HIGH : LOW;
    return pinLevels[pin];
}
int digitalPinToInterrupt(int pin) { return pin; }
void attachInterrupt(int pin, void (*handler)(), int mode)
{
    interruptHandlers[pin] = handler;
    interruptModes[pin] = mode;
}

static void setInputLevel(int pin, int value)
{
    const int previous = pinLevels[pin];
    pinLevels[pin] = value;
    if (previous == LOW && value == HIGH &&
        interruptModes[pin] == RISING && interruptHandlers[pin])
        interruptHandlers[pin]();
}

static void shutdownOkPulse()
{
    setInputLevel(kShutdownOkPin, HIGH);
    clockMs += 75;
    setInputLevel(kShutdownOkPin, LOW);
}

static void tick(uint32_t now)
{
    clockMs = now;
    updateController(now);
}

int main()
{
    setup();
    assert(pinModes[kRequestShutdownPin] == OUTPUT_OPEN_DRAIN);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    assert(pinModes[kShutdownOkPin] == INPUT_PULLDOWN);
    assert(interruptHandlers[kShutdownOkPin] != nullptr);
    assert(interruptModes[kShutdownOkPin] == RISING);
    shutdownOkPulse();
    assert(!shutdownOkPending());

    inputVoltage = 9.0f;
    tick(0);
    tick(6000);
    assert(state == State::BootWaitForPower);
    inputVoltage = 12.0f;
    for (uint32_t t = 7000; t <= 12000; t += 1000)
        tick(t);
    assert(state == State::Booting);
    requestLineHigh = true;
    tick(13000);
    tick(17999);
    assert(state == State::Booting);
    tick(18000);
    assert(state == State::Idle);

    inputVoltage = 9.0f;
    tick(19000);
    assert(state == State::Grace);
    inputVoltage = 12.0f;
    for (uint32_t t = 20000; t <= 24000; t += 1000)
        tick(t);
    assert(state == State::Grace);
    tick(25000);
    assert(state == State::Idle);
    inputVoltage = 9.0f;
    tick(26000);
    assert(state == State::Grace);
    inputVoltage = 0.0f;
    const uint32_t graceDeadline = 26000 + kGracePeriodMs;
    tick(graceDeadline - 1);
    assert(state == State::Grace);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(graceDeadline);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    assert(pinLevels[kBuckEnablePin] == LOW);
    inputVoltage = 12.0f;
    shutdownOkPulse();
    tick(graceDeadline + 1000);
    assert(state == State::Recovery);
    for (uint32_t t = graceDeadline + 2000; t <= graceDeadline + 6000; t += 1000)
        tick(t);
    assert(state == State::Booting);
    tick(graceDeadline + 7000);
    tick(graceDeadline + 12000);
    assert(state == State::Idle);

    inputVoltage = 0.0f;
    tick(700000);
    assert(state == State::Grace);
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
    setInputLevel(kShutdownOkPin, HIGH);
    assert(!shutdownOkPending());
    tick(706000);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    packVoltage = 6.9f;
    tick(707000);
    assert(state == State::Shutdown);
    assert(pinLevels[kBuckEnablePin] == LOW);
    setInputLevel(kShutdownOkPin, LOW);
    packVoltage = 8.0f;

    inputVoltage = 12.0f;
    for (uint32_t t = 708000; t <= 712000; t += 1000)
        tick(t);
    shutdownOkPulse();
    tick(713000);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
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
    assert(state == State::Booting);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    shutdownOkPulse();
    assert(!shutdownOkPending());
    tick(722000);
    tick(727000);
    assert(state == State::Idle);

    inputVoltage = 0.0f;
    packVoltage = 6.3f;
    tick(730000);
    tick(731000);
    tick(732000);
    assert(state == State::Grace);
    tick(733000);
    assert(state == State::Shutdown);
    tick(734000);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinReads[4] == 0);

    // Power returns during shutdown, but the Pi never signals completion.
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    setBuck(true);
    enterGrace(800000);
    tick(801000);
    tick(802000);
    tick(803000);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    assert(!shutdownOkPending());
    inputVoltage = 12.0f;
    for (uint32_t t = 804000; t <= 809000; t += 1000)
        tick(t);
    const uint32_t shutdownDeadline = 803000 + kShutdownWatchdogMs;
    tick(shutdownDeadline - 1);
    assert(state == State::Shutdown);
    assert(pinLevels[kBuckEnablePin] == LOW);
    tick(shutdownDeadline);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    tick(shutdownDeadline + 1999);
    assert(state == State::Recovery);
    tick(shutdownDeadline + 2000);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(shutdownDeadline + 3000);
    tick(shutdownDeadline + 8000);
    assert(state == State::Idle);

    // The battery floor must enter Recovery without a shutdown confirmation.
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
    assert(pinLevels[kRequestShutdownPin] == LOW);
    tick(1110000);
    assert(state == State::Recovery);
    inputVoltage = 12.0f;
    for (uint32_t t = 1111000; t <= 1115000; t += 1000)
        tick(t);
    assert(state == State::Recovery);
    tick(1116000);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(1117000);
    tick(1122000);
    assert(state == State::Idle);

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

    // The Grace deadline also works across millis() wraparound.
    packVoltage = 8.0f;
    const uint32_t graceStart = UINT32_MAX - 1000U;
    enterGrace(graceStart);
    tick(graceStart + kGracePeriodMs - 1U);
    assert(state == State::Grace);
    tick(graceStart + kGracePeriodMs);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    // Stable power at the deadline takes precedence over the Grace timer.
    enterGrace(400000);
    tick(400000);
    inputVoltage = 12.0f;
    tick(400000 + kGracePeriodMs - kMainsRecoveryStableMs);
    assert(state == State::Grace);
    tick(400000 + kGracePeriodMs);
    assert(state == State::Idle);

    // Power loss during boot waits until readiness; low battery is acted on then.
    setBuck(true);
    digitalWrite(kRequestShutdownPin, HIGH);
    requestLineHigh = false;
    enterBooting(800000);
    inputVoltage = 0.0f;
    packVoltage = 6.3f;
    tick(800000);
    tick(810000);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    requestLineHigh = true;
    tick(811000);
    tick(815999);
    assert(state == State::Booting);
    requestLineHigh = false;
    tick(816000);
    requestLineHigh = true;
    tick(817000);
    tick(821999);
    assert(state == State::Booting);
    tick(822000);
    assert(state == State::Shutdown);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    // A missing ready indication cannot hold boot forever, including on wrap.
    requestLineHigh = false;
    packVoltage = 8.0f;
    shutdownRequestActive = false;
    digitalWrite(kRequestShutdownPin, HIGH);
    const uint32_t bootStart = UINT32_MAX - 1000U;
    enterBooting(bootStart);
    tick(bootStart + kBootWatchdogMs - 1U);
    assert(state == State::Booting);
    tick(bootStart + kBootWatchdogMs);
    assert(state == State::Grace);
    assert(stateStartedAt == bootStart + kBootWatchdogMs);

    // The watchdog wins if the ready signal arrives too close to its deadline.
    inputVoltage = 12.0f;
    requestLineHigh = false;
    enterBooting(200000);
    tick(200000);
    requestLineHigh = true;
    tick(200000 + kBootWatchdogMs - 1000U);
    assert(state == State::Booting);
    tick(200000 + kBootWatchdogMs);
    assert(state == State::Idle);
}
