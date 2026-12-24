#include <Arduino.h> // Include the Arduino core library

#include <array>
#include <cstdint>

#define VERSION "1.1.0"

// Set to 0 to disable debug mode for testing with normal timings
#define DEBUG_MODE 1

// Set to 0 to disable the buck converter at all times; 1 allows normal control
#define NO_BUCK 1

// Set to 1 to measure the ADC inputs without running the state machine
#define CAL_ADC 0

// Set to 0 to silence the state/voltage debug output on the serial port.
#define DEBUG_PRINT 1

// Set to 1 to skip the ADC and use a fixed battery voltage (for boards
// without the cell-window front end, e.g. an ESP32 NodeMCU). Set it below
// kCellLowShutdownV to test the low-voltage Grace exit.
#define SIMULATE_BATTERY 0
constexpr float kSimulatedBatteryV = 7.8f;

// The unnamed namespace below keeps these constants, variables, and functions
// local to this source file. It avoids name conflicts with symbols in other files
// while keeping the UPS implementation private to main.cpp.
namespace
{
    constexpr int kAdcSamples = 32; // Samples averaged per battery measurement

    // Cell window front end (R50 = 20K), least-squares fit of 32 measured points
    // at a 5.00 V supply (8.6 V -> 689 mV ... 5.5 V -> 102 mV).
    // V_adc = Gain * (V_bat - Offset). Max error about 13 mV on the pack voltage.

    constexpr float kFrontEndGain = 0.18974f;
    constexpr float kFrontEndOffsetV = 4.973f;
    constexpr float kBatteryVoltageCalibrationOffsetV = -0.0947f;

    constexpr float kMainsDividerTopOhms = 1100000.0f;
    constexpr float kMainsDividerBottomOhms = 56000.0f;
    constexpr float kMainsAvailableV = 10.0f;
    constexpr uint32_t kMainsSampleIntervalMs = 1000UL;
    constexpr uint32_t kMainsRecoveryStableMs = 5000UL;
    constexpr uint32_t kStartupStatusDelayMs = 2000UL;

    constexpr float kCellLowShutdownV = 7.0f; // 2S pack voltage threshold
    constexpr float kCellFloorV = 6.4f;       // buck-off floor during ShutDown
    constexpr std::uint8_t kLowVoltageConfirmReads = 3;
    constexpr uint32_t kBatteryCheckIntervalMs = 1000UL;

#if defined(UPS_BOARD_ESP32C3_WAVESHARE) && CONFIG_IDF_TARGET_ESP32C3
    // Waveshare ESP32-C3 Zero pin map
    constexpr int kShutdownOkPin = 6;
    constexpr int kRequestShutdownPin = 5;
    constexpr int kBuckEnablePin = 7;
    constexpr int kStatusPin = 3;
    constexpr int kForceShutdownButtonPin = 21;
    constexpr int kBattery_ADC_Pin = 0;
    constexpr int kMains_ADC_Pin = 1; // 12 V mains monitor
    // Waveshare ESP32-C3 Zero has on-board WS2812 RGB LED. Shows the state in
    // colour with the same flash pattern as the Status LED.
    constexpr int kRgbLedPin = 10;
#define USE_RGB_STATUS 1

#elif CONFIG_IDF_TARGET_ESP32C3
    // ESP32-C3 Mini Generic pin map
    constexpr int kShutdownOkPin = 6;
    constexpr int kRequestShutdownPin = 5;
    constexpr int kBuckEnablePin = 7;
    constexpr int kStatusPin = 3;
    constexpr int kForceShutdownButtonPin = 21;
    constexpr int kBattery_ADC_Pin = 0;
    constexpr int kMains_ADC_Pin = 1; // 12 V mains monitor
#define USE_RGB_STATUS 0
#else
    // ESP32 WROOM32 breadboard test pin map
    constexpr int kShutdownOkPin = 27;
    constexpr int kRequestShutdownPin = 16;
    constexpr int kBuckEnablePin = 25;
    constexpr int kStatusPin = 17;
    constexpr int kForceShutdownButtonPin = 26;
    constexpr int kBattery_ADC_Pin = 34;
    constexpr int kMains_ADC_Pin = 35; // 12 V mains monitor
#define USE_RGB_STATUS 0
#endif

#if DEBUG_MODE
    constexpr uint32_t kShutdownWatchdogMs = 1UL * 10UL * 1000UL; // 10s during testing
    // Maximum time on battery before requesting shutdown
    constexpr uint32_t kGracePeriodMs = 1UL * 10UL * 1000UL; // 10s during testing
#else
    constexpr uint32_t kShutdownWatchdogMs = 4UL * 60UL * 1000UL; // 4min
    // Maximum time on battery before requesting shutdown
    constexpr uint32_t kGracePeriodMs = 5UL * 60UL * 1000UL; // 5min
#endif

    constexpr uint32_t kPowerInterruptionMs = 2000UL; // 2s, to be verified on real Pi
    constexpr uint32_t kBootPeriodMs = 35UL * 1000UL; // Booting time in seconds on Trixy:
                                                      //   230s on a Pi 1 Model B (no WiFi)
                                                      //   35s on a Pi 4 Model B (no WiFi))
                                                      //   120s on Pi Zero W (including WiFi)
                                                      // measure it on your fully loaded Pi for accuracy

    constexpr uint32_t kRecoveryPeriodMs = 1UL * 60UL * 1000UL; // 1min

    constexpr uint32_t kForceShutdownButtonDebounceMs = 50UL;

    // State machine for UPS operation
    enum class State : std::uint8_t
    {
        BootWaitForPower,
        Booting,
        Idle,
        Grace,
        ForceShutdown,
        Shutdown,
        Recovery,
    };

    State state = State::BootWaitForPower; // Initial state
    uint32_t stateStartedAt = 0;
    uint32_t lastBatteryCheckAt = 0;
    uint32_t lastMainsSampleAt = 0;
    uint32_t mainsAvailableSince = 0;
    std::uint8_t lowVoltageReads = 0;
    uint32_t lastAdcLogAt = 0;
    float mainsVoltage = 0.0f;
    bool mainsVoltageSampled = false;
    bool hardwareConfigured = false;
    bool mainsAvailableTiming = false;
    bool statusOutput = false;
    State statusState = State::BootWaitForPower;
    portMUX_TYPE shutdownOkMux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool shutdownRequestActive = false;
    volatile bool shutdownOkReceived = false;
    volatile bool shutdownOkUnreported = false;
    bool forceShutdownButtonRawPressed = false;
    bool forceShutdownButtonPressed = false;
    uint32_t forceShutdownButtonLastChangeAt = 0;
    bool forcedShutdown = false;
    bool restartButtonPressed = false;
    bool restartRequested = false;

    void IRAM_ATTR onShutdownOk()
    {
        portENTER_CRITICAL_ISR(&shutdownOkMux);
        if (shutdownRequestActive)
        {
            if (!shutdownOkReceived)
            {
                shutdownOkUnreported = true;
            }
            shutdownOkReceived = true;
        }
        portEXIT_CRITICAL_ISR(&shutdownOkMux);
    }

    bool shutdownOkPending()
    {
        portENTER_CRITICAL(&shutdownOkMux);
        const bool received = shutdownOkReceived;
        portEXIT_CRITICAL(&shutdownOkMux);
        return received;
    }

    /*********************************************************************
     * Check if a certain duration has elapsed since a given timestamp
     * Called by: logAdc(), batteryLow(), checkBatteryFloor(), updateMainsVoltage(),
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
            kShutdownOkPin,
            kRequestShutdownPin,
            kBuckEnablePin,
            kStatusPin,
            kForceShutdownButtonPin,
            kBattery_ADC_Pin,
            kMains_ADC_Pin,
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
        case State::Booting:
            return "Booting";
        case State::Idle:
            return "Idle";
        case State::Grace:
            return "Grace";
        case State::ForceShutdown:
            return "ForceShutdown";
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
    }

    /*********************************************************************
     * Enter the Grace state while running on battery power.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     * Returns: void
     */
    void enterGrace(uint32_t now)
    {
        enterState(State::Grace, now);
    }

    void enterBooting(uint32_t now)
    {
        enterState(State::Booting, now);
    }

    /*********************************************************************
     * Enter the beginShutdown state while running on battery power.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController()
     * Returns: void
     */
    void beginShutdown(uint32_t now)
    {
        portENTER_CRITICAL(&shutdownOkMux);
        shutdownOkReceived = false;
        digitalWrite(kRequestShutdownPin, LOW);
        shutdownRequestActive = true;
        portEXIT_CRITICAL(&shutdownOkMux);
        enterState(State::Shutdown, now);
    }

    /*********************************************************************
     * SetBuck
     * EN is driven through an N-MOSFET that pulls the buck EN low, so the GPIO
     * is active-low for the buck. The gate pull-up keeps the buck off while the
     * controller boots.
     * Parameters: enabled - true to enable the buck, false to disable it
     * Called by: setup() and updateController()
     * Returns: void
     */
    void setBuck(bool enabled)
    {
        digitalWrite(kBuckEnablePin, NO_BUCK && enabled ? LOW : HIGH);
    }

#if USE_RGB_STATUS

    /*********************************************************************
     * Determine the color for the RGB LED based on the current state
     * Colour per state, scaled down to keep the LED brightness comfortable.
     * Parameters: s - state to display; r/g/b - output colour values
     * Called by: setStatus()
     * Returns: void; r/g/b are updated output parameters
     */
    void stateColor(State s, std::uint8_t &r, std::uint8_t &g, std::uint8_t &b)
    {
        constexpr std::uint8_t kLevel = 8;
        r = g = b = 0;
        switch (s)
        {
        case State::Booting:
        case State::Idle:
            r = kLevel; // red
            break;
        case State::Grace:
            g = kLevel; // green
            break;
        case State::ForceShutdown:
            r = kLevel; // magenta
            b = kLevel;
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
            std::uint8_t r, g, b;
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
        case State::Booting:
            on = stateElapsed % 1000UL < 500UL;
            break;
        case State::Idle:
            on = stateElapsed % 5000UL < 500UL;
            break;
        case State::Grace:
            on = stateElapsed % 2000UL < 500UL;
            break;
        case State::ForceShutdown:
            on = true;
            break;
        case State::Recovery:
            on = stateElapsed % 1000UL < 500UL;
            break;
        case State::Shutdown:
            on = stateElapsed % 1000UL < 500UL;
            break;
        case State::BootWaitForPower:
            break;
        }

        setStatus(on);
    }

    /*********************************************************************
     * Read the averaged calibrated pin voltage in volts
     * Used to provide consistent averaged voltage readings.
     * Parameters: pin - ADC GPIO pin to read
     * Called by: readBatteryVoltage(), readMainsVoltage(), and logAdc()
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

    float batteryVoltageFromPin(float pinVoltage)
    {
        return pinVoltage / kFrontEndGain + kFrontEndOffsetV +
               kBatteryVoltageCalibrationOffsetV;
    }

    float readMainsVoltage()
    {
        const float pinVoltage = readPinVolts(kMains_ADC_Pin);
        return pinVoltage * (kMainsDividerTopOhms + kMainsDividerBottomOhms) /
               kMainsDividerBottomOhms;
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
        return batteryVoltageFromPin(readPinVolts(kBattery_ADC_Pin));
#endif
    }

    void updateMainsVoltage(uint32_t now)
    {
        if (mainsVoltageSampled &&
            !elapsed(now, lastMainsSampleAt, kMainsSampleIntervalMs))
        {
            return;
        }

        lastMainsSampleAt = now;
        mainsVoltage = readMainsVoltage();
        mainsVoltageSampled = true;
        if (mainsVoltage < kMainsAvailableV)
        {
            mainsAvailableTiming = false;
        }
        else if (!mainsAvailableTiming)
        {
            mainsAvailableTiming = true;
            mainsAvailableSince = now;
        }
#if DEBUG_PRINT
        static bool startupStatusPrinted = false;
        const float cellVoltage = readBatteryVoltage();
        if (!startupStatusPrinted &&
            elapsed(now, 0, kStartupStatusDelayMs))
        {
            startupStatusPrinted = true;
            Serial.print("\r\n\r\n");
            Serial.printf("DIY UPS Controller v%s", VERSION);
            Serial.print("\r\n\r\n");
        }
        else if (startupStatusPrinted)
        {
            Serial.printf("[%lu s] State: %s | Input: %.2f V | Cell: %.2f V\n",
                          static_cast<unsigned long>(now / 1000UL), stateName(state),
                          mainsVoltage, cellVoltage);
        }
#endif
    }

#if CAL_ADC

    /*********************************************************************
     * Log the ADC readings at regular intervals
     * Prints the averaged battery ADC pin voltage and derived pack voltage
     * in calibration mode.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController() or loop()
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
        const float inputV = readMainsVoltage();
        Serial.printf("[%lu s] ADC pin: Bat=%.1f mV | Vbat=%.3f V | Input=%.3f V\n",
                      static_cast<unsigned long>(now / 1000UL), batPinV * 1000.0f,
                      batteryVoltageFromPin(batPinV), inputV);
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
        lowVoltageReads = (vBat < kCellLowShutdownV)
                              ? static_cast<std::uint8_t>(lowVoltageReads + 1)
                              : 0;
        return lowVoltageReads >= kLowVoltageConfirmReads;
    }

    /*********************************************************************
     * Warn when the pack drops below the floor.
     * Parameters: now - current millisecond timestamp
     * Called by: updateController(), while in the Shutdown state
     * Returns: bool - true when the pack is below the floor
     */
    bool checkBatteryFloor(uint32_t now)
    {
        if (!elapsed(now, lastBatteryCheckAt, kBatteryCheckIntervalMs))
        {
            return false;
        }
        lastBatteryCheckAt = now;

        const float vBat = readBatteryVoltage();
        if (vBat < kCellFloorV)
        {
            Serial.printf("[%lu s] WARNING: battery %.2f V below %.2f V floor\n",
                          static_cast<unsigned long>(now / 1000UL), vBat, kCellFloorV);
            return true;
        }
        return false;
    }

    bool updateForceShutdownButton(uint32_t now)
    {
        const bool rawPressed = digitalRead(kForceShutdownButtonPin) == LOW;

        if (rawPressed != forceShutdownButtonRawPressed)
        {
            forceShutdownButtonRawPressed = rawPressed;
            forceShutdownButtonLastChangeAt = now;
        }

        if (elapsed(now, forceShutdownButtonLastChangeAt,
                    kForceShutdownButtonDebounceMs) &&
            forceShutdownButtonPressed != forceShutdownButtonRawPressed)
        {
            forceShutdownButtonPressed = forceShutdownButtonRawPressed;
        }

        return forceShutdownButtonPressed;
    }

    void updateController(uint32_t now)
    {
        portENTER_CRITICAL(&shutdownOkMux);
        const bool reportShutdownOk = shutdownOkUnreported;
        shutdownOkUnreported = false;
        portEXIT_CRITICAL(&shutdownOkMux);
        if (reportShutdownOk)
        {
            Serial.printf("[%lu s] Shutdown_OK received\n",
                          static_cast<unsigned long>(now / 1000UL));
        }

        updateMainsVoltage(now);
        const bool mainsAvailable = mainsVoltageSampled && mainsAvailableTiming;
        const bool mainsStable = mainsAvailable &&
                                 elapsed(now, mainsAvailableSince, kMainsRecoveryStableMs);
        const bool buttonWasDown = forceShutdownButtonPressed;
        const bool forceShutdownButtonDown = updateForceShutdownButton(now);

        if (forceShutdownButtonDown &&
            state != State::ForceShutdown &&
            state != State::Shutdown &&
            state != State::Recovery)
        {
#if DEBUG_PRINT
            Serial.printf("[%lu s] Force-shutdown button pressed\n",
                          static_cast<unsigned long>(now / 1000UL));
#endif
            forcedShutdown = true;
            restartButtonPressed = false;
            restartRequested = false;
            enterState(State::ForceShutdown, now);
        }

        switch (state)
        {
        case State::BootWaitForPower:
            if (mainsStable)
            {
                // Power has become good, proceed with startup sequence.
                // Power the Pi by enabling the buck converter.
                setBuck(true);
                enterBooting(now);
            }
            break;

        case State::Booting:
            if (elapsed(now, stateStartedAt, kBootPeriodMs))
            {
                if (mainsAvailable)
                {
                    enterState(State::Idle, now);
                }
                else
                {
                    enterGrace(now);
                }
            }
            break;

        case State::Idle:
            if (!mainsAvailable)
            {
                // Power has been lost while idle, enter grace period.
                enterGrace(now);
            }
            break;

        case State::Grace:
            if (batteryLow(now))
            {
                beginShutdown(now);
            }
            else if (mainsStable)
            {
                enterState(State::Idle, now);
            }
            else if (elapsed(now, stateStartedAt, kGracePeriodMs))
            {
#if DEBUG_PRINT
                Serial.printf("[%lu s] Grace period expired; requesting shutdown\n",
                              static_cast<unsigned long>(now / 1000UL));
#endif
                beginShutdown(now);
            }
            break;

        case State::ForceShutdown:
            if (!forceShutdownButtonDown)
            {
#if DEBUG_PRINT
                Serial.printf("[%lu s] Force-shutdown button released; requesting shutdown\n",
                              static_cast<unsigned long>(now / 1000UL));
#endif
                beginShutdown(now);
            }
            break;

        case State::Shutdown:
            // End shutdown when the Pi is down, the battery reaches its floor,
            // or the shutdown watchdog expires.
            if (checkBatteryFloor(now) ||
                shutdownOkPending() ||
                elapsed(now, stateStartedAt, kShutdownWatchdogMs))
            {
                if (elapsed(now, stateStartedAt, kShutdownWatchdogMs))
                {
                    Serial.printf("[%lu s] WARNING: shutdown watchdog expired\n",
                                  static_cast<unsigned long>(now / 1000UL));
                }
                setBuck(false);
                enterState(State::Recovery, now);
            }
            break;

        case State::Recovery:
            // In the recovery state, we give time for the Pi to be completely power-less
            // and wait for main power to stabilize after the shutdown.
            // After that we can safely resume the normal UPS operation.
            if (forcedShutdown && !restartRequested)
            {
                if (forceShutdownButtonDown && !buttonWasDown)
                {
                    restartButtonPressed = true;
                }
                else if (restartButtonPressed && !forceShutdownButtonDown)
                {
                    restartRequested = true;
#if DEBUG_PRINT
                    Serial.printf("[%lu s] Restart requested\n",
                                  static_cast<unsigned long>(now / 1000UL));
#endif
                }
            }
            if ((!forcedShutdown || (restartRequested && !forceShutdownButtonDown)) &&
                mainsStable && elapsed(now, stateStartedAt, kPowerInterruptionMs))
            {
                portENTER_CRITICAL(&shutdownOkMux);
                shutdownRequestActive = false;
                digitalWrite(kRequestShutdownPin, HIGH);
                shutdownOkReceived = false;
                portEXIT_CRITICAL(&shutdownOkMux);
                forcedShutdown = false;
                restartButtonPressed = false;
                restartRequested = false;
                setBuck(true);
                enterBooting(now);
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

    digitalWrite(kForceShutdownButtonPin, HIGH);
    pinMode(kForceShutdownButtonPin, INPUT_PULLUP);
    digitalWrite(kRequestShutdownPin, HIGH);
    pinMode(kRequestShutdownPin, OUTPUT_OPEN_DRAIN);
    setBuck(false);
    pinMode(kBuckEnablePin, OUTPUT);
    digitalWrite(kStatusPin, LOW);
    pinMode(kStatusPin, OUTPUT);
    pinMode(kShutdownOkPin, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(kShutdownOkPin), onShutdownOk, RISING);
    pinMode(kMains_ADC_Pin, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(kMains_ADC_Pin, ADC_0db);

#if !SIMULATE_BATTERY || CAL_ADC
    pinMode(kBattery_ADC_Pin, INPUT);
    analogSetPinAttenuation(kBattery_ADC_Pin, ADC_0db);
#endif

#if CAL_ADC
    Serial.println("ADC calibration mode: state machine stopped, buck off");
#else
    enterState(State::BootWaitForPower, millis());
#endif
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

#if CAL_ADC
    static uint32_t lastStatusToggleAt = 0;
    const uint32_t now = millis();
    if (elapsed(now, lastStatusToggleAt, 1000UL))
    {
        lastStatusToggleAt = now;
        setStatus(!statusOutput);
    }
    logAdc(now);
#else
    updateController(millis()); // Update the controller with the current time in milliseconds
#endif
}
