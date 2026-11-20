#include <Arduino.h> // Include the Arduino core library for setup() and loop() functions

#include <array>
#include <cstdint>

// Set to 0 to disable debug mode for testing
#define DEBUG_MODE 1

// Set to 0 to silence the state/voltage debug output on the serial port.
#define DEBUG_PRINT 1

// Set to 1 to print the raw ADC pin voltages once per second while in Idle,
// for calibrating the front end. Works with SIMULATE_BATTERY on or off.
#define ADC_LOG 1

// Set to 1 to skip the ADC and use a fixed battery voltage (for boards
// without the cell-window front end, e.g. an ESP32 NodeMCU). Set it below
// kCellLowShutdownV to test the low-voltage Grace exit.
#define SIMULATE_BATTERY 0
constexpr float kSimulatedBatteryV = 7.8f;

namespace
{
    constexpr int kAdcSamples = 32; // Samples averaged per battery measurement

    // Cell window front end (R50 = 20K), least-squares fit of 32 measured points
    // at a 5.00 V supply (8.6 V -> 689 mV ... 5.5 V -> 102 mV).
    // V_adc = Gain * (V_bat - Offset). Max error about 13 mV on the pack voltage.
    // Measured with a 5.00 V rail only; the rail dependence is not compensated yet.
    constexpr float kFrontEndGain = 0.18974f;
    constexpr float kFrontEndOffsetV = 4.973f;

    constexpr float kCellLowShutdownV = 7.4f; // 2S pack voltage threshold
    constexpr float kCellFloorV = 6.4f;       // log-only warning during ShutDown
    constexpr uint8_t kLowVoltageConfirmReads = 3;
    constexpr uint32_t kBatteryCheckIntervalMs = 1000UL;

    constexpr int kUnassignedPin = -1;

#if defined(UPS_BOARD_ESP32C3_WAVESHARE) && CONFIG_IDF_TARGET_ESP32C3
    // Waveshare ESP32-C3 Zero pin map
    constexpr int kPi3v3SensePin = 6;
    constexpr int kRequestShutdownPin = 5;
    constexpr int kPowerGoodPin = 4;
    constexpr int kBuckEnablePin = 7;
    constexpr int kStatusPin = 3;
    constexpr int kBattery_ADC_Pin = 0;
    constexpr int kVcc_ADC_Pin = 1; // 5 V rail monitor
    // Waveshare ESP32-C3 Zero has on-board WS2812 RGB LED. Shows the state in
    // colour with the same flash pattern as the Status LED.
    constexpr int kRgbLedPin = 10;
#define USE_RGB_STATUS 1

#elif CONFIG_IDF_TARGET_ESP32C3
    // ESP32-C3 Mini Generic pin map
    constexpr int kPi3v3SensePin = 6;
    constexpr int kRequestShutdownPin = 5;
    constexpr int kPowerGoodPin = 4;
    constexpr int kBuckEnablePin = 7;
    constexpr int kStatusPin = 3;
    constexpr int kBattery_ADC_Pin = 0;
    constexpr int kVcc_ADC_Pin = 1; // 5 V rail monitor
#define USE_RGB_STATUS 0
#else
    // ESP32 WROOM32 breadboard test pin map
    constexpr int kPi3v3SensePin = 27;
    constexpr int kRequestShutdownPin = 16;
    constexpr int kPowerGoodPin = 26;
    constexpr int kBuckEnablePin = 25;
    constexpr int kStatusPin = 17;
    constexpr int kBattery_ADC_Pin = 34;
    constexpr int kVcc_ADC_Pin = 35; // 5 V rail monitor
#define USE_RGB_STATUS 0
#endif

    // 5 V rail divider, to get it more precise,
    // measure the actual resistor values:
    // 396.6k (top) / 55.49k (bottom), about 8.15:1.
    constexpr float kVccDividerRatio = (396600.0f + 55490.0f) / 55490.0f;

    constexpr uint32_t kPowerGoodSampleMs = 1000UL; // PWR_Good sample interval

#if DEBUG_MODE
    constexpr uint32_t kGracePeriodMs = 1UL * 10UL * 1000UL;      // 10s during testing
    constexpr uint32_t kShutdownWatchdogMs = 1UL * 10UL * 1000UL; // 10s during testing
#else
    constexpr uint32_t kGracePeriodMs = 3UL * 60UL * 1000UL;      // 3min
    constexpr uint32_t kShutdownWatchdogMs = 4UL * 60UL * 1000UL; // 4min
#endif

    constexpr uint32_t kPowerInterruptionMs = 2000UL; // 2s, to be verified on real Pi
    constexpr uint32_t kStartupFlashMs = 6000UL;      // 6s

    // State machine for UPS operation
    enum class State : uint8_t
    {
        BootWaitForPower,
        StartupFlash,
        Idle,
        Grace,
        Shutdown,
        Recovery,
    };

    State state = State::BootWaitForPower; // Initial state
    uint32_t stateStartedAt = 0;
    uint32_t lastBatteryCheckAt = 0;
    uint8_t lowVoltageReads = 0;
    uint32_t lastAdcLogAt = 0;
    bool floorWarned = false;
    bool batteryBelowFloor = false;
    bool hardwareConfigured = false;
    bool powerReturnedDuringShutdown = false;
    bool statusOutput = false;
    State statusState = State::BootWaitForPower;

    /*********************************************************************
     * Check if a certain duration has elapsed since a given timestamp
     * Called by: logAdc(), batteryLow(), checkBatteryFloor(), readPowerGood(),
     * and updateController()
     * Parameters: now - current timestamp; since - earlier timestamp;
     * duration - interval to compare
     * Returns: bool - true if the duration has elapsed, false otherwise
     */
    bool elapsed(uint32_t now, uint32_t since, uint32_t duration)
    {
        return static_cast<uint32_t>(now - since) >= duration;
    }

    /*********************************************************************
     * Check if all required pins are defined correctly
     * Only needed during the prototyping and debugging phase.
     * Can be removed or disabled in production code.
     *
     * Parameters: none
     * Called by: setup()
     * Returns: bool - true if all pins are configured correctly,
     *  false otherwise
     */
    bool pinsAreConfigured()
    {
        constexpr std::array<int, 7> pins = {
            kPi3v3SensePin,
            kRequestShutdownPin,
            kPowerGoodPin,
            kBuckEnablePin,
            kStatusPin,
            kBattery_ADC_Pin,
            kVcc_ADC_Pin,
        };

        for (size_t i = 0; i < pins.size(); ++i)
        {
            if (pins[i] < 0)
            {
                return false;
            }
            for (size_t j = i + 1; j < pins.size(); ++j)
            {
                if (pins[i] == pins[j])
                {
                    return false;
                }
            }
        }
        return true;
    }

    /*********************************************************************
     * Get the name of a state as a string for debugging/logging purposes
     * Parameters: s - state to convert to text
     *
     * Returns: const char* - name of the state as a string
     * Called by: enterState()
     */
    const char *stateName(State s)
    {
        switch (s)
        {
        case State::BootWaitForPower:
            return "BootWaitForPower";
        case State::StartupFlash:
            return "StartupFlash";
        case State::Idle:
            return "Idle";
        case State::Grace:
            return "Grace";
        case State::Shutdown:
            return "Shutdown";
        case State::Recovery:
            return "Recovery";
        }
        return "Unknown";
    }

    /*********************************************************************
     * Transition to a new state and initialize state timing and counters
     * Parameters: next - state to enter; now - current millisecond timestamp
     * Called by: enterGrace(), setup(), and updateController()
     * Returns: void
     */
    void enterState(State next, uint32_t now)
    {
        if (next == state && stateStartedAt != 0)
        {
            return;
        }
        state = next;
        stateStartedAt = now;
        lastBatteryCheckAt = now;
        lowVoltageReads = 0;
        floorWarned = false;
        batteryBelowFloor = false;
#if DEBUG_PRINT
        Serial.printf("[%lu ms] State: %s\n", static_cast<unsigned long>(now),
                      stateName(next));
#endif
    }

    /*********************************************************************
     * Enter the Grace state, which is a temporary state bridging main power
     * glitches before we start the shutdown process
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     * Returns: void
     */
    void enterGrace(uint32_t now)
    {
        enterState(State::Grace, now);
    }

    /*********************************************************************
     * EN is driven through an N-MOSFET that pulls the buck EN low, so the GPIO
     * is active-low for the buck. The gate pull-up keeps the buck off while the
     * controller boots.
     * Parameters: enabled - true to enable the buck, false to disable it
     * Called by: setup() and updateController()
     * Returns: void
     */
    void setBuck(bool enabled)
    {
        digitalWrite(kBuckEnablePin, enabled ? LOW : HIGH);
    }

#if USE_RGB_STATUS

    /*********************************************************************
     * Determine the color for the RGB LED based on the current state
     * Colour per state, scaled down to keep the LED brightness comfortable.
     * Parameters: s - state to display; r/g/b - output colour values
     * Called by: setStatus()
     * Returns: void; r/g/b are updated output parameters
     */
    void stateColor(State s, uint8_t &r, uint8_t &g, uint8_t &b)
    {
        constexpr uint8_t kLevel = 8;
        r = g = b = 0;
        switch (s)
        {
        case State::StartupFlash:
        case State::Idle:
            r = kLevel; // red
            break;
        case State::Grace:
            g = kLevel; // green
            break;
        case State::Shutdown:
            b = kLevel; // blue
            break;
        case State::Recovery:
            r = kLevel; // yellow
            g = kLevel;
            break;
        case State::BootWaitForPower:
            break;
        }
    }
#endif

    /*********************************************************************
     * Set the status LED and RGB LED based on the current state
     * and on/off flag
     * Parameters: on - true to turn the status outputs on,
     *     false to turn them off
     * Called by: updateStatus()
     * Returns: void
     */
    void setStatus(bool on)
    {
        if (on != statusOutput || state != statusState)
        {
            digitalWrite(kStatusPin, on ? HIGH : LOW);
            statusOutput = on;
            statusState = state;
#if USE_RGB_STATUS
            uint8_t r, g, b;
            stateColor(state, r, g, b);
            // This LED shows red and green swapped with the core's byte order
            neopixelWrite(kRgbLedPin, on ? g : 0, on ? r : 0, on ? b : 0);
#endif
        }
    }

    /*********************************************************************
     * Update the status LED based on the current state and elapsed time
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     * Returns: void
     */
    void updateStatus(uint32_t now)
    {
        const uint32_t stateElapsed = static_cast<uint32_t>(now - stateStartedAt);
        bool on = false;

        switch (state)
        {
        case State::StartupFlash:
            on = stateElapsed < kStartupFlashMs &&
                 ((stateElapsed / 1000UL) % 2UL == 0UL);
            break;
        case State::Idle:
            on = stateElapsed % 5000UL < 500UL;
            break;
        case State::Grace:
            on = stateElapsed % 2000UL < 500UL;
            break;
        case State::Recovery:
            on = stateElapsed % 1000UL < 500UL;
            break;
        case State::Shutdown:
            on = batteryBelowFloor || stateElapsed % 1000UL < 500UL;
            break;
        case State::BootWaitForPower:
            break;
        }

        setStatus(on);
    }

    /*********************************************************************
     * Read the averaged calibrated pin voltage in volts
     * Used for both ADC pins to provide consistent averaged voltage readings.
     * Parameters: pin - ADC GPIO pin to read
     * Called by: readBatteryVoltage(), readVccVoltage(), and logAdc()
     * Returns: float - averaged calibrated pin voltage in volts
     */
    float readPinVolts(int pin)
    {
        uint32_t totalMv = 0;
        for (int i = 0; i < kAdcSamples; i++)
        {
            // analogReadMilliVolts applies the factory calibration
            totalMv += analogReadMilliVolts(pin);
            delay(1);
        }
        return (totalMv / static_cast<float>(kAdcSamples)) / 1000.0f;
    }

    /*********************************************************************
     * Parameters: none
     * Called by: batteryLow() and checkBatteryFloor()
     * Returns: float - 2S pack voltage in volts
     */
    float readBatteryVoltage()
    {
#if SIMULATE_BATTERY
        return kSimulatedBatteryV;
#else
        return readPinVolts(kBattery_ADC_Pin) / kFrontEndGain + kFrontEndOffsetV;
#endif
    }

    /*********************************************************************
     * Parameters: none
     * Called by: batteryLow(), checkBatteryFloor(), and updateController()
     * Returns: float - 5 V rail voltage in volts. Logged only; not yet used to compensate
     * the battery reading. The compensation is necessary for consistent readings
     * between the UPS-generated 5 V rail and the USB-supplied 5 V rail.
     */
    float readVccVoltage()
    {
#if SIMULATE_BATTERY
        return 5.0f;
#else
        return readPinVolts(kVcc_ADC_Pin) * kVccDividerRatio;
#endif
    }

#if ADC_LOG

    /*********************************************************************
     * Log the ADC readings at regular intervals
     * Called while Idle to print the averaged mV at both ADC pins plus the
     * derived pack and rail voltages.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     * Returns: void
     */
    void logAdc(uint32_t now)
    {
        if (!elapsed(now, lastAdcLogAt, 1000UL))
        {
            return;
        }
        lastAdcLogAt = now;

        const float batPinV = readPinVolts(kBattery_ADC_Pin);
        const float vccPinV = readPinVolts(kVcc_ADC_Pin);
        Serial.printf("[%lu ms] ADC pin: Bat=%.1f mV  Vcc=%.1f mV | Vbat=%.3f V  Vcc=%.3f V\n",
                      static_cast<unsigned long>(now), batPinV * 1000.0f,
                      vccPinV * 1000.0f,
                      batPinV / kFrontEndGain + kFrontEndOffsetV,
                      vccPinV * kVccDividerRatio);
    }
#endif

    /*********************************************************************
     * Check if the battery voltage is low
     * Parameters: now - current millisecond timestamp
     * Called by: updateController(), while in the Grace state
     * Returns: bool - true after low voltage is confirmed for the required reads
     */
    bool batteryLow(uint32_t now)
    {
        if (!elapsed(now, lastBatteryCheckAt, kBatteryCheckIntervalMs))
        {
            return false;
        }
        lastBatteryCheckAt = now;

        const float vBat = readBatteryVoltage();
#if DEBUG_PRINT
        Serial.printf("[%lu ms] Battery: %.2f V  Vcc: %.3f V\n",
                      static_cast<unsigned long>(now), vBat, readVccVoltage());
#endif
        lowVoltageReads = (vBat < kCellLowShutdownV)
                              ? static_cast<uint8_t>(lowVoltageReads + 1)
                              : 0;
        return lowVoltageReads >= kLowVoltageConfirmReads;
    }

    /*********************************************************************
     * Log-only for now: warn once per ShutDown when the pack
     * drops below the floor.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController(), while in the Shutdown state
     * Returns: void
     */
    void checkBatteryFloor(uint32_t now)
    {
        if (!elapsed(now, lastBatteryCheckAt, kBatteryCheckIntervalMs))
        {
            return;
        }
        lastBatteryCheckAt = now;

        const float vBat = readBatteryVoltage();
#if DEBUG_PRINT
        Serial.printf("[%lu ms] Battery: %.2f V  Vcc: %.3f V\n",
                      static_cast<unsigned long>(now), vBat, readVccVoltage());
#endif
        batteryBelowFloor = vBat < kCellFloorV;
        if (batteryBelowFloor && !floorWarned)
        {
            floorWarned = true;
            Serial.printf("[%lu ms] WARNING: battery %.2f V below %.2f V floor\n",
                          static_cast<unsigned long>(now), vBat, kCellFloorV);
        }
    }

    /*********************************************************************
     * PWR_Good is an indication of the presence of the main power supply.
     * Hi is pwr_good, low indicates a loss of main power.
     * It is sampled once per kPowerGoodSampleMs; the last sample is held
     * in between, so contact bounce or noise between samples is ignored.
     *
     * Returns: bool - true if main power is present, false otherwise
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     */
    bool readPowerGood(uint32_t now)
    {
        static bool sample = false;
        static uint32_t sampledAt = 0;
        static bool sampled = false;

        if (!sampled || elapsed(now, sampledAt, kPowerGoodSampleMs))
        {
            sample = digitalRead(kPowerGoodPin) == HIGH;
            sampledAt = now;
            sampled = true;
        }
        return sample;
    }

    /*********************************************************************
     * Update the controller state based on power status,
     * battery voltage, and elapsed time.
     *
     * Returns: void
     * Parameters: now - current millisecond timestamp
     * Called by: loop()
     */
    void updateController(uint32_t now)
    {
        const bool powerGood = readPowerGood(now);

        switch (state)
        {
        case State::BootWaitForPower:
#if DEBUG_PRINT
        {
            static uint32_t lastWaitingLogAt = 0;
            if (!powerGood && elapsed(now, lastWaitingLogAt, 1000UL))
            {
                lastWaitingLogAt = now;
                Serial.printf("[%lu ms] BootWaitForPower: PWR_Good GPIO%d is low\n",
                              static_cast<unsigned long>(now), kPowerGoodPin);
            }
        }
#endif
            if (powerGood)
            {
                // Power has become good, proceed with startup sequence.
                // Power the Pi by enabling the buck converter.
                setBuck(true);
                enterState(State::StartupFlash, now);
            }
            break;

        case State::StartupFlash:
            if (!powerGood)
            {
                // Power has been lost during startup flash, enter grace period.
                enterGrace(now);
            }
            else if (elapsed(now, stateStartedAt, kStartupFlashMs))
            {
                enterState(State::Idle, now);
            }
            break;

        case State::Idle:
#if ADC_LOG
            logAdc(now);
#endif
            if (!powerGood)
            {
                // Power has been lost while idle, enter grace period.
                enterGrace(now);
            }
            break;

        case State::Grace:
            // In the grace period, wait for power to return when it was a temporary glitch
            // or when we deem it to be a serious power outage when the period expires.
            // We also start the powerdown sequence immediately if the battery voltage
            // remains low for the configured confirmation period.
            if (powerGood)
            {
                enterState(State::Idle, now);
            }
            else if (elapsed(now, stateStartedAt, kGracePeriodMs) ||
                     batteryLow(now))
            {
                digitalWrite(kRequestShutdownPin, HIGH);
                powerReturnedDuringShutdown = false;
                enterState(State::Shutdown, now);
            }
            break;

        case State::Shutdown:
            // In the shutdown state, we wait for the Pi to power down (3V3 indicator) or
            // for the watchdog period to expire.
            // In the shutdown state, also monitor power status and battery floor.
            checkBatteryFloor(now);
            if (powerGood)
            {
                powerReturnedDuringShutdown = true;
            }
            if (digitalRead(kPi3v3SensePin) == LOW ||
                elapsed(now, stateStartedAt, kShutdownWatchdogMs))
            {
                setBuck(false);
                enterState(State::Recovery, now);
            }
            break;

        case State::Recovery:
            // In the recovery state, we give time for the Pi to be completely power-less
            // and wait for main power to stabilize after the shutdown.
            // After that we can safely resume the normal UPS operation.
            if ((powerReturnedDuringShutdown &&
                 elapsed(now, stateStartedAt, kPowerInterruptionMs)) ||
                (!powerReturnedDuringShutdown && powerGood))
            {
                digitalWrite(kRequestShutdownPin, LOW);
                setBuck(true);
                enterState(State::Idle, now);
            }
            break;
        }

        updateStatus(now);
    }

} // namespace

/*********************************************************************
 * Arduino type Setup function
 * Parameters: none
 * Called by: Arduino framework once after reset or power-up
 * Returns: void
 */
void setup()
{
    Serial.begin(115200);
#if DEBUG_PRINT
    Serial.println("Startup: setup entered");
#endif

    if (!pinsAreConfigured())
    {
        Serial.println(
            "ERROR: Assign seven unique GPIO pins in src/main.cpp before use.");
        return;
    }
    hardwareConfigured = true;

    digitalWrite(kRequestShutdownPin, LOW);
    pinMode(kRequestShutdownPin, OUTPUT);
    setBuck(false);
    pinMode(kBuckEnablePin, OUTPUT);
    digitalWrite(kStatusPin, LOW);
    pinMode(kStatusPin, OUTPUT);
    pinMode(kPi3v3SensePin, INPUT_PULLUP);
    pinMode(kPowerGoodPin, INPUT_PULLDOWN);

#if !SIMULATE_BATTERY || ADC_LOG
    pinMode(kBattery_ADC_Pin, INPUT);
    pinMode(kVcc_ADC_Pin, INPUT);
    analogReadResolution(12);
    // 0 dB for the low-level front-end output; re-check the range on each chip
    analogSetPinAttenuation(kBattery_ADC_Pin, ADC_0db);
    analogSetPinAttenuation(kVcc_ADC_Pin, ADC_0db);
#endif

    // Sample the initial state of the Pi 3.3V sense pin to see if the Pi is running or not
    const bool pi3v3Present = digitalRead(kPi3v3SensePin) == HIGH;
    Serial.printf("Startup sample: 3V3_sense=%s\n",
                  pi3v3Present ? "high" : "low");

    enterState(State::BootWaitForPower, millis());
}

/*********************************************************************
 * Arduino type Loop function
 * Parameters: none
 * Called repeatedly by: Arduino framework
 * Returns: void
 */
void loop()
{
    if (!hardwareConfigured)
    {
        delay(1000); // Wait for 1 second before retrying if hardware is not configured
        return;
    }

    updateController(millis()); // Update the controller with the current time in milliseconds
}
