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
    assert(pinModes[kForceShutdownButtonPin] == INPUT_PULLUP);
    assert(pinLevels[kForceShutdownButtonPin] == HIGH);
    assert(interruptHandlers[kShutdownOkPin] != nullptr);
    assert(interruptModes[kShutdownOkPin] == RISING);
    shutdownOkPulse();
    assert(!shutdownOkPending());
    tick(0);
    assert(Serial.output.find("Shutdown_OK received") == std::string::npos);

    inputVoltage = 9.0f;
    tick(0);
    tick(6000);
    assert(state == State::BootWaitForPower);
    inputVoltage = 12.0f;
    for (uint32_t t = 7000; t <= 12000; t += 1000)
        tick(t);
    assert(state == State::Booting);
    const uint32_t initialBootStart = 12000;
    assert(pinLevels[kStatusPin] == HIGH);
    tick(initialBootStart + 500U);
    assert(pinLevels[kStatusPin] == LOW);
    tick(initialBootStart + 1000U);
    assert(pinLevels[kStatusPin] == HIGH);
    tick(initialBootStart + 1500U);
    assert(pinLevels[kStatusPin] == LOW);
    tick(initialBootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(initialBootStart + kBootPeriodMs);
    assert(state == State::Idle);

    const uint32_t initialBootEnd = initialBootStart + kBootPeriodMs;
    inputVoltage = 9.0f;
    tick(initialBootEnd + 1000U);
    assert(state == State::Grace);
    inputVoltage = 12.0f;
    for (uint32_t t = initialBootEnd + 2000U; t <= initialBootEnd + 6000U; t += 1000U)
        tick(t);
    assert(state == State::Grace);
    tick(initialBootEnd + 7000U);
    assert(state == State::Idle);
    inputVoltage = 9.0f;
    tick(initialBootEnd + 8000U);
    assert(state == State::Grace);
    inputVoltage = 0.0f;
    const uint32_t graceDeadline = initialBootEnd + 8000U + kGracePeriodMs;
    tick(graceDeadline - 1);
    assert(state == State::Grace);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(graceDeadline);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    assert(pinLevels[kBuckEnablePin] == LOW);
    inputVoltage = 12.0f;
    Serial.output.clear();
    shutdownOkPulse();
    tick(graceDeadline + 1000);
    assert(state == State::Recovery);
    const auto confirmation = Serial.output.find("Shutdown_OK received");
    assert(confirmation != std::string::npos);
    shutdownOkPulse();
    for (uint32_t t = graceDeadline + 2000; t <= graceDeadline + 6000; t += 1000)
        tick(t);
    assert(Serial.output.find("Shutdown_OK received", confirmation + 1) == std::string::npos);
    assert(state == State::Booting);
    const uint32_t firstRecoveryBootStart = graceDeadline + 6000U;
    tick(firstRecoveryBootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(firstRecoveryBootStart + kBootPeriodMs);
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
    const uint32_t secondRecoveryBootStart = 721000;
    tick(secondRecoveryBootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(secondRecoveryBootStart + kBootPeriodMs);
    assert(state == State::Idle);

    inputVoltage = 0.0f;
    packVoltage = 6.3f;
    const uint32_t secondRecoveryBootEnd = secondRecoveryBootStart + kBootPeriodMs;
    tick(secondRecoveryBootEnd + 1000U);
    assert(state == State::Grace);
    tick(secondRecoveryBootEnd + 2000U);
    tick(secondRecoveryBootEnd + 3000U);
    assert(state == State::Grace);
    tick(secondRecoveryBootEnd + 4000U);
    assert(state == State::Shutdown);
    tick(secondRecoveryBootEnd + 5000U);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinReads[kForceShutdownButtonPin] > 0);

    // Power returns during shutdown, but the Pi never signals completion.
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    setBuck(true);
    const uint32_t watchdogGraceStart = secondRecoveryBootEnd + 10000U;
    enterGrace(watchdogGraceStart);
    tick(watchdogGraceStart + 1000U);
    tick(watchdogGraceStart + 2000U);
    tick(watchdogGraceStart + 3000U);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    assert(!shutdownOkPending());
    inputVoltage = 12.0f;
    for (uint32_t t = watchdogGraceStart + 4000U; t <= watchdogGraceStart + 9000U; t += 1000U)
        tick(t);
    const uint32_t shutdownDeadline = watchdogGraceStart + 3000U + kShutdownWatchdogMs;
    tick(shutdownDeadline - 1);
    assert(state == State::Shutdown);
    assert(pinLevels[kBuckEnablePin] == LOW);
    tick(shutdownDeadline);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    Serial.output.clear();
    shutdownOkPulse();
    tick(shutdownDeadline + 1999);
    assert(state == State::Recovery);
    assert(Serial.output.find("Shutdown_OK received") != std::string::npos);
    tick(shutdownDeadline + 2000);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    const uint32_t secondPowerCycleBootStart = shutdownDeadline + 2000U;
    tick(secondPowerCycleBootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(secondPowerCycleBootStart + kBootPeriodMs);
    assert(state == State::Idle);

    // The battery floor must enter Recovery without a shutdown confirmation.
    inputVoltage = 0.0f;
    packVoltage = 6.9f;
    const uint32_t secondPowerCycleBootEnd = secondPowerCycleBootStart + kBootPeriodMs;
    tick(secondPowerCycleBootEnd + 1000U);
    tick(secondPowerCycleBootEnd + 2000U);
    tick(secondPowerCycleBootEnd + 3000U);
    tick(secondPowerCycleBootEnd + 4000U);
    assert(state == State::Shutdown);
    packVoltage = 6.3f;
    tick(secondPowerCycleBootEnd + 5000U);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    const uint32_t floorRecoveryStart = secondPowerCycleBootEnd + 5000U;
    tick(floorRecoveryStart + 6000U);
    assert(state == State::Recovery);
    inputVoltage = 12.0f;
    for (uint32_t t = floorRecoveryStart + 7000U; t <= floorRecoveryStart + 11000U; t += 1000U)
        tick(t);
    assert(state == State::Recovery);
    const uint32_t thirdRecoveryBootStart = floorRecoveryStart + 12000U;
    tick(thirdRecoveryBootStart);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(thirdRecoveryBootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(thirdRecoveryBootStart + kBootPeriodMs);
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

    // Booting ignores readiness and battery signals for its full period.
    setBuck(true);
    digitalWrite(kRequestShutdownPin, HIGH);
    const uint32_t bootStart = UINT32_MAX - 60000U;
    inputVoltage = 0.0f;
    packVoltage = 6.3f;
    enterBooting(bootStart);
    tick(bootStart + kBootPeriodMs - 1U);
    assert(state == State::Booting);
    tick(bootStart + kBootPeriodMs);
    assert(state == State::Grace);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    assert(pinReads[kRequestShutdownPin] == 0);
    tick(bootStart + kBootPeriodMs + 1000U);
    tick(bootStart + kBootPeriodMs + 2000U);
    assert(state == State::Grace);
    tick(bootStart + kBootPeriodMs + 3000U);
    assert(state == State::Shutdown);

    // The force-shutdown button is active-low and requires a debounce interval.
    // The status LED stays on while held, and shutdown starts only after release.
    inputVoltage = 12.0f;
    shutdownOkPulse();
    tick(clockMs + 1000U);
    assert(state == State::Recovery);
    const uint32_t forceRecoveryStart = clockMs;
    tick(forceRecoveryStart + kPowerInterruptionMs - 1U);
    assert(state == State::Recovery);
    tick(forceRecoveryStart + kMainsRecoveryStableMs - 1U);
    assert(state == State::Recovery);
    tick(forceRecoveryStart + kMainsRecoveryStableMs);
    assert(state == State::Booting);
    const uint32_t forceBootStart = clockMs;
    tick(forceBootStart + kBootPeriodMs);
    assert(state == State::Idle);

    setInputLevel(kForceShutdownButtonPin, LOW);
    const uint32_t forcePressAt = clockMs;
    tick(forcePressAt);
    tick(forcePressAt + kForceShutdownButtonDebounceMs - 1U);
    assert(state == State::Idle);
    tick(forcePressAt + kForceShutdownButtonDebounceMs);
    assert(state == State::ForceShutdown);
    assert(pinLevels[kStatusPin] == HIGH);
    tick(clockMs + 100U);
    assert(state == State::ForceShutdown);
    assert(pinLevels[kStatusPin] == HIGH);

    setInputLevel(kForceShutdownButtonPin, HIGH);
    const uint32_t forceReleaseAt = clockMs;
    tick(forceReleaseAt);
    tick(forceReleaseAt + kForceShutdownButtonDebounceMs - 1U);
    assert(state == State::ForceShutdown);
    tick(forceReleaseAt + kForceShutdownButtonDebounceMs);
    assert(state == State::Shutdown);
    assert(pinLevels[kRequestShutdownPin] == LOW);

    // A press begun before Recovery must not be interpreted as a restart.
    setInputLevel(kForceShutdownButtonPin, LOW);
    tick(clockMs + 1U);
    tick(clockMs + kForceShutdownButtonDebounceMs);
    shutdownOkPulse();
    tick(clockMs + 1U);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    tick(clockMs + kMainsRecoveryStableMs + kPowerInterruptionMs);
    assert(state == State::Recovery);
    setInputLevel(kForceShutdownButtonPin, HIGH);
    tick(clockMs + 1U);
    tick(clockMs + kForceShutdownButtonDebounceMs);
    tick(clockMs + kPowerInterruptionMs);
    assert(state == State::Recovery);
    assert(pinLevels[kRequestShutdownPin] == LOW);
    assert(pinLevels[kBuckEnablePin] == HIGH);

    // A new press and release requests restart, but stable mains is still required.
    inputVoltage = 0.0f;
    tick(clockMs + kMainsSampleIntervalMs);
    setInputLevel(kForceShutdownButtonPin, LOW);
    tick(clockMs + 1U);
    tick(clockMs + kForceShutdownButtonDebounceMs);
    assert(state == State::Recovery);
    tick(clockMs + 100U);
    assert(state == State::Recovery);
    setInputLevel(kForceShutdownButtonPin, HIGH);
    tick(clockMs + 1U);
    tick(clockMs + kForceShutdownButtonDebounceMs - 1U);
    assert(state == State::Recovery);
    tick(clockMs + 1U);
    assert(state == State::Recovery);
    assert(pinLevels[kBuckEnablePin] == HIGH);
    inputVoltage = 12.0f;
    tick(clockMs + kMainsSampleIntervalMs);
    const uint32_t mainsRestoredAt = clockMs;
    tick(mainsRestoredAt + kMainsRecoveryStableMs - kForceShutdownButtonDebounceMs - 1U);
    assert(state == State::Recovery);
    setInputLevel(kForceShutdownButtonPin, LOW);
    tick(clockMs);
    tick(clockMs + kForceShutdownButtonDebounceMs);
    tick(mainsRestoredAt + kMainsRecoveryStableMs);
    assert(state == State::Recovery);
    setInputLevel(kForceShutdownButtonPin, HIGH);
    tick(clockMs + 1U);
    tick(clockMs + kForceShutdownButtonDebounceMs);
    assert(state == State::Booting);
    assert(pinLevels[kBuckEnablePin] == LOW);
    assert(pinLevels[kRequestShutdownPin] == HIGH);
    tick(clockMs + 1U);
    assert(state == State::Booting);
}
