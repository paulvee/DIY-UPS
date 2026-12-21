#if defined(UPS_SHUTDOWN_SIGNAL_TEST)

#include <Arduino.h>

namespace
{
    constexpr int kRequestPin = 5;
    constexpr int kShutdownOkPin = 6;
    constexpr uint32_t kStatusIntervalMs = 5000;

    portMUX_TYPE signalMux = portMUX_INITIALIZER_UNLOCKED;
    volatile bool armed = false;
    volatile uint32_t requestCount = 0;
    volatile uint32_t acceptedCount = 0;
    volatile uint32_t ignoredCount = 0;

    void IRAM_ATTR onRequest()
    {
        portENTER_CRITICAL_ISR(&signalMux);
        armed = true;
        ++requestCount;
        portEXIT_CRITICAL_ISR(&signalMux);
    }

    void IRAM_ATTR onShutdownOk()
    {
        portENTER_CRITICAL_ISR(&signalMux);
        if (armed)
        {
            armed = false;
            ++acceptedCount;
        }
        else
        {
            ++ignoredCount;
        }
        portEXIT_CRITICAL_ISR(&signalMux);
    }
}

void setup()
{
    Serial.begin(115200);
    pinMode(kRequestPin, INPUT);
    pinMode(kShutdownOkPin, INPUT_PULLDOWN);
    attachInterrupt(digitalPinToInterrupt(kRequestPin), onRequest, FALLING);
    attachInterrupt(digitalPinToInterrupt(kShutdownOkPin), onShutdownOk, RISING);
    Serial.println("Shutdown signal test: inputs only; waiting for request");
}

void loop()
{
    static uint32_t reportedRequests = 0;
    static uint32_t reportedAccepted = 0;
    static uint32_t reportedIgnored = 0;
    static uint32_t lastStatusAt = 0;

    portENTER_CRITICAL(&signalMux);
    const uint32_t requests = requestCount;
    const uint32_t accepted = acceptedCount;
    const uint32_t ignored = ignoredCount;
    const bool waitingForConfirmation = armed;
    portEXIT_CRITICAL(&signalMux);

    if (requests != reportedRequests)
    {
        Serial.printf("Request falling edges: %lu; test armed\n",
                      static_cast<unsigned long>(requests));
        reportedRequests = requests;
    }
    if (accepted != reportedAccepted)
    {
        Serial.printf("Shutdown_OK captured: %lu\n",
                      static_cast<unsigned long>(accepted));
        reportedAccepted = accepted;
    }
    if (ignored != reportedIgnored)
    {
        Serial.printf("Shutdown_OK ignored (no request): %lu\n",
                      static_cast<unsigned long>(ignored));
        reportedIgnored = ignored;
    }

    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - lastStatusAt) >= kStatusIntervalMs)
    {
        lastStatusAt = now;
        Serial.printf("Request input: %s; %s\n",
                      digitalRead(kRequestPin) == LOW ? "low" : "high",
                      waitingForConfirmation ? "waiting for Shutdown_OK" : "waiting for request");
    }
    delay(10);
}

#endif
