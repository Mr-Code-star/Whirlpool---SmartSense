/**
 * @file sketch.ino
 * @brief Whirlpool SmartSense Load Manager - Embedded Application (IoT Final Exam).
 *
 * ---------------------------------------------------------------------------
 * Title      : SmartSense Load Manager
 * Purpose    : Adjusts water and detergent dosing of a washing machine from the
 *              real-time weight of the laundry load (HX711 + 2 servo valves).
 * Board      : ESP32 DevKit C v4 (Wokwi)
 * Framework  : ModestIoT (Sensor / Actuator / Event based design)
 * Course     : 1ASI0572 - Desarrollo de Soluciones IoT, NRC 17757
 * Author     : [YOUR FIRST NAME AND LAST NAME]
 * ---------------------------------------------------------------------------
 */

#include <Arduino.h>
#include <ModestIoT.h>
#include <ArduinoJson.h>
#include "RTClib.h"
// #include "WiFi.h" <-- ELIMINADO porque ModestIoT ya incluye la gestión de red y MAC.

// ==========================================================================
// 1. CONSTANTS
// ==========================================================================

/** @name Company and developer information shown at boot */
///@{
static const char* const COMPANY_NAME = "Whirlpool Corporation";
static const char* const PRODUCT_NAME = "SmartSense Load Manager";
static const char* const DEVELOPER_NAME = "VITALY BACA CAMARGO ARTURO";
static const char* const COURSE_NRC = "17757";
static const char* const FIRMWARE_VERSION = "SSD-808 FW 1.0.0";
///@}

/** @brief Custom MAC (first 4 hex digits = last 4 digits of student code). Must match diagram.json. */
static const char* const DEVICE_MAC_ADDRESS = "18:73:A4:CF:12:34";

/** @name Hardware pins */
///@{
static const int FRONT_LOAD_CELL_DATA_PIN = 5;
static const int FRONT_LOAD_CELL_CLOCK_PIN = 4;
static const int WATER_VALVE_PIN = 13;
static const int DETERGENT_VALVE_PIN = 12;
static const int CYCLE_SELECTOR_BUTTON_PIN = 25;
static const int START_BUTTON_PIN = 26;
static const int LED_GREEN_PIN = 2;
static const int LED_RED_PIN = 14;
static const int LCD_I2C_ADDRESS = 0x27;
static const int LCD_COLUMNS = 16;
static const int LCD_ROWS = 2;
///@}

/** @name Load limits */
///@{
static const float MINIMUM_WEIGHT_IN_GRAMS = 500.0f;
static const float MAXIMUM_WEIGHT_IN_GRAMS = 12000.0f;
static const float MINIMUM_VALID_WEIGHT_IN_KG = 0.5f;
static const float MAXIMUM_VALID_WEIGHT_IN_KG = 10.0f;
static const float GRAMS_PER_KILOGRAM = 1000.0f;
static const float MILLILITERS_PER_LITER = 1000.0f;
static const long MINIMUM_RAW_VALUE = 0;
static const long FRONT_LEFT_WOKWI_MAXIMUM_RAW_VALUE = 21000;
static const int LOAD_CELL_FILTER_DEPTH = 5;
///@}

/** @name Cycle constants (alpha in ml/kg, k in L/kg) */
///@{
static const float DETERGENT_CONSTANT_DELICATES = 5.0f;
static const float WATER_FACTOR_DELICATES = 6.0f;
static const float DETERGENT_CONSTANT_NORMAL = 10.0f;
static const float WATER_FACTOR_NORMAL = 4.0f;
static const float DETERGENT_CONSTANT_HEAVY = 15.0f;
static const float WATER_FACTOR_HEAVY = 3.0f;
///@}

/** @name Flow rates (L/s) */
///@{
static const float WATER_FLOW_RATE_LITERS_PER_SECOND = 0.5f;
static const float DETERGENT_FLOW_RATE_LITERS_PER_SECOND = 0.05f;
///@}

/** @name Timing */
///@{
static const int ASYNC_ENGINE_QUEUE_DEPTH = 16;
static const unsigned long SERIAL_BAUD_RATE = 115200;
static const unsigned long BOOT_DELAY_IN_MILLISECONDS = 1000;
static const unsigned long SAMPLING_INTERVAL_IN_MILLISECONDS = 500;
static const unsigned long MAIN_LOOP_DELAY_IN_MILLISECONDS = 60000;
static const int TIMER_GROUP_INDEX = 0;
static const unsigned long BUTTON_DEBOUNCE_IN_MILLISECONDS = 150;
static const unsigned long TELEMETRY_INTERVAL_IN_MILLISECONDS = 5000;
static const unsigned long INACTIVITY_CHECK_INTERVAL_IN_MILLISECONDS = 1000;
static const unsigned long CYCLE_PROGRESS_INTERVAL_IN_MILLISECONDS = 100;
static const unsigned long STAND_BY_TIMEOUT_IN_MILLISECONDS = 30000;
static const float MILLISECONDS_PER_SECOND = 1000.0f;
///@}

/** @name Event identifiers and misc */
///@{
static const int TELEMETRY_TIMER_EVENT_IDENTIFIER = 100;
static const int INACTIVITY_TIMER_EVENT_IDENTIFIER = 101;
static const int CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER = 102;
static const int DATE_TEXT_BUFFER_SIZE = 20;
static const int JSON_DOCUMENT_CAPACITY = 512;
///@}

/** @name JSON keys (names as required by the case statement) */
///@{
static const char* const KEY_MAC = "deviceMacAddress";
static const char* const KEY_OPERATION_MODE = "operationMode";
static const char* const KEY_LOAD_WEIGHT = "loadWeitghtInKg";
static const char* const KEY_DETERGENT_ANGLE = "detergentValveAngle";
static const char* const KEY_WATER_ANGLE = "waterValveAngle";
static const char* const KEY_SYSTEM_STATE = "systemState";
static const char* const KEY_CREATED_AT = "createdAt";
///@}

/** @brief I2C bus configuration (SDA, SCL, frequency). */
static const I2cBusConfiguration SMART_SENSE_I2C_CONFIGURATION{21, 22, 100000};

// ==========================================================================
// 2. STATE DEFINITIONS
// ==========================================================================

/** @brief Washing cycle types. */
enum class CycleType { DELICATES, NORMAL, HEAVY_DUTY };

/** @brief System states reported in the status update. */
enum class SystemState { STAND_BY, ACTIVE, WAITING_START, ERROR };

/** @brief Operation modes reported in the status update. */
enum class OperationMode { STAND_BY, ACTIVE };

// ==========================================================================
// 3. DEVICE
// ==========================================================================

/**
 * @class SmartSenseLoadManager
 * @brief Main device: reads the load, doses water/detergent and reports status.
 */
class SmartSenseLoadManager : public Device {
private:
    ArduinoI2cBus i2cBus;
    LoadCellAmplifier frontLoadCell;
    ServoMotor waterValve;
    ServoMotor detergentValve;
    Button cycleSelectorButton;
    Button startButton;
    Led statusLedGreen;
    Led statusLedRed;
    CharacterLcdDisplay statusDisplay;
    RTC_DS1307 rtc;

    float totalWeightInGrams;
    bool isCalibrated;
    bool isRtcAvailable;
    bool isSleeping;
    CycleType currentCycle;
    SystemState currentState;
    OperationMode currentOperationMode;

    unsigned long lastActivityTime;
    unsigned long cycleStartTime;
    unsigned long waterOpenDurationInMilliseconds;
    unsigned long detergentOpenDurationInMilliseconds;
    bool isWaterValveOpen;
    bool isDetergentValveOpen;

    /** @brief Current load in kilograms. */
    float getWeightInKg() const { return totalWeightInGrams / GRAMS_PER_KILOGRAM; }

    /** @brief Writes two lines on the LCD. */
    void updateLcd(const char* line1, const char* line2) {
        statusDisplay.setLineBuffer(0, line1);
        statusDisplay.setLineBuffer(1, line2);
        statusDisplay.handle(CharacterLcdDisplay::UPDATE_TEXT_COMMAND);
    }

    /** @brief Green = cycle running, Red = error, both off otherwise. */
    void updateLeds() {
        const bool isError = (currentState == SystemState::ERROR);
        const bool isActive = (currentState == SystemState::ACTIVE);
        statusLedRed.handle(isError ? Led::TURN_ON_COMMAND : Led::TURN_OFF_COMMAND);
        statusLedGreen.handle(isActive ? Led::TURN_ON_COMMAND : Led::TURN_OFF_COMMAND);
    }

    /** @brief Changes the system state and refreshes the LEDs. */
    void setState(SystemState newState) {
        currentState = newState;
        updateLeds();
    }

    /** @brief Closes both valves. */
    void closeValves() {
        waterValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
        detergentValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
        isWaterValveOpen = false;
        isDetergentValveOpen = false;
    }

    /** @brief Turns the LCD backlight on after standby. */
    void wakeUp() {
        lastActivityTime = millis();
        if (isSleeping) {
            isSleeping = false;
            statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_ON_COMMAND);
        }
    }

    /** @brief Enters low power: backlight off, valves closed, state STAND_BY. */
    void enterStandBy() {
        isSleeping = true;
        currentOperationMode = OperationMode::STAND_BY;
        closeValves();
        setState(SystemState::STAND_BY);
        updateLcd("Standby", "No load");
        statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_OFF_COMMAND);
        Serial.println("[State] STAND_BY");
    }

    /** @brief Enters ERROR state: valves closed imperatively, red LED on. */
    void enterError(const char* line1, const char* line2) {
        currentOperationMode = OperationMode::STAND_BY;
        closeValves();
        setState(SystemState::ERROR);
        updateLcd(line1, line2);
        Serial.println("[State] ERROR");
    }

    /** @brief Name of the current cycle for display. */
    const char* getCycleName() const {
        switch (currentCycle) {
            case CycleType::DELICATES: return "Delicates";
            case CycleType::NORMAL:    return "Normal";
            default:                   return "Heavy Duty";
        }
    }

    const char* getStateName() const {
        switch (currentState) {
            case SystemState::STAND_BY:      return "STAND_BY";
            case SystemState::ACTIVE:        return "ACTIVE";
            case SystemState::WAITING_START: return "WAITING_START";
            default:                         return "ERROR";
        }
    }

    /** @brief Prints the JSON status update to the console. */
    void sendTelemetry() {
        char dateText[DATE_TEXT_BUFFER_SIZE] = "N/A";
        if (isRtcAvailable) {
            const DateTime now = rtc.now();
            snprintf(dateText, sizeof(dateText), "%04d-%02d-%02d %02d:%02d:%02d",
                     now.year(), now.month(), now.day(), now.hour(), now.minute(), now.second());
        }

        StaticJsonDocument<JSON_DOCUMENT_CAPACITY> doc;
        doc[KEY_MAC] = DEVICE_MAC_ADDRESS;
        doc[KEY_OPERATION_MODE] = (currentOperationMode == OperationMode::ACTIVE) ? "ACTIVE" : "STAND_BY";
        doc[KEY_LOAD_WEIGHT] = getWeightInKg();
        doc[KEY_DETERGENT_ANGLE] = detergentValve.getCurrentActiveAngleInDegrees();
        doc[KEY_WATER_ANGLE] = waterValve.getCurrentActiveAngleInDegrees();
        doc[KEY_SYSTEM_STATE] = getStateName();
        doc[KEY_CREATED_AT] = dateText;

        String jsonString;
        serializeJson(doc, jsonString);
        Serial.println(jsonString);
    }

    /** @brief Validates the load, computes dosing/opening times and opens the valves. */
    void startCycle() {
        const float weightKg = getWeightInKg();
        if (weightKg < MINIMUM_VALID_WEIGHT_IN_KG || weightKg > MAXIMUM_VALID_WEIGHT_IN_KG) {
            enterError("ERROR: weight", "out of range");
            return;
        }

        float alpha = 0.0f;
        float k = 0.0f;
        switch (currentCycle) {
            case CycleType::DELICATES:
                alpha = DETERGENT_CONSTANT_DELICATES; k = WATER_FACTOR_DELICATES; break;
            case CycleType::NORMAL:
                alpha = DETERGENT_CONSTANT_NORMAL; k = WATER_FACTOR_NORMAL; break;
            case CycleType::HEAVY_DUTY:
                alpha = DETERGENT_CONSTANT_HEAVY; k = WATER_FACTOR_HEAVY; break;
        }

        const float detergentVolumeMl = alpha * weightKg;
        const float waterVolumeL = k * weightKg;
        const float detergentTimeSec = (detergentVolumeMl / MILLILITERS_PER_LITER) / DETERGENT_FLOW_RATE_LITERS_PER_SECOND;
        const float waterTimeSec = waterVolumeL / WATER_FLOW_RATE_LITERS_PER_SECOND;

        waterOpenDurationInMilliseconds = (unsigned long)(waterTimeSec * MILLISECONDS_PER_SECOND);
        detergentOpenDurationInMilliseconds = (unsigned long)(detergentTimeSec * MILLISECONDS_PER_SECOND);

        Serial.printf("[Cycle] %s | Weight: %.2f kg | Water: %.2f L (%.2f s) | Detergent: %.2f ml (%.2f s)\n",
                      getCycleName(), weightKg, waterVolumeL, waterTimeSec, detergentVolumeMl, detergentTimeSec);

        currentOperationMode = OperationMode::ACTIVE;
        setState(SystemState::ACTIVE);
        updateLcd("Cycle ACTIVE", "Filling...");

        cycleStartTime = millis();
        waterValve.handle(ServoMotor::LOCK_TO_MAXIMUM_LIMIT_COMMAND);
        detergentValve.handle(ServoMotor::LOCK_TO_MAXIMUM_LIMIT_COMMAND);
        isWaterValveOpen = true;
        isDetergentValveOpen = true;
    }

    /** @brief Closes each valve when its opening time (t_open) has elapsed. */
    void updateCycleProgress() {
        if (currentState != SystemState::ACTIVE) return;

        const unsigned long elapsed = millis() - cycleStartTime;
        if (isWaterValveOpen && elapsed >= waterOpenDurationInMilliseconds) {
            waterValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
            isWaterValveOpen = false;
            Serial.println("[Cycle] Water valve closed");
        }
        if (isDetergentValveOpen && elapsed >= detergentOpenDurationInMilliseconds) {
            detergentValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
            isDetergentValveOpen = false;
            Serial.println("[Cycle] Detergent valve closed");
        }
        if (!isWaterValveOpen && !isDetergentValveOpen) {
            currentOperationMode = OperationMode::STAND_BY;
            lastActivityTime = millis();
            setState(SystemState::WAITING_START);
            updateLcd("Cycle complete", "START to repeat");
            Serial.println("[Cycle] Completed");
        }
    }

    /** @brief Reacts to a new weight reading. */
    void handleWeightReading() {
        totalWeightInGrams = frontLoadCell.getWeightInGrams();
        if (currentState == SystemState::ACTIVE) return;

        const float weightKg = getWeightInKg();
        if (weightKg > MAXIMUM_VALID_WEIGHT_IN_KG) {
            wakeUp();
            if (currentState != SystemState::ERROR) enterError("ERROR: weight", "out of range");
        } else if (weightKg >= MINIMUM_VALID_WEIGHT_IN_KG) {
            if (currentState == SystemState::STAND_BY || currentState == SystemState::ERROR) {
                wakeUp();
                setState(SystemState::WAITING_START);
                updateLcd("Load detected", "Press START");
                Serial.println("[State] WAITING_START");
            }
        } else if (currentState == SystemState::WAITING_START || currentState == SystemState::ERROR) {
            lastActivityTime = millis();
            setState(SystemState::STAND_BY);
            updateLcd("No load", "Add laundry");
            Serial.println("[State] STAND_BY (no load)");
        }
    }

public:
    SmartSenseLoadManager(int frontDataPin, int frontClockPin, int waterPin, int detergentPin,
                          int ledGreen, int ledRed, uint8_t lcdAddr)
    : Device(SAMPLING_INTERVAL_IN_MILLISECONDS, TIMER_GROUP_INDEX),
      i2cBus(),
      frontLoadCell(frontDataPin, frontClockPin, MINIMUM_WEIGHT_IN_GRAMS, MAXIMUM_WEIGHT_IN_GRAMS,
                    MINIMUM_RAW_VALUE, FRONT_LEFT_WOKWI_MAXIMUM_RAW_VALUE, LOAD_CELL_FILTER_DEPTH, this),
      waterValve(waterPin, 0, this),
      detergentValve(detergentPin, 0, this),
      cycleSelectorButton(CYCLE_SELECTOR_BUTTON_PIN, BUTTON_DEBOUNCE_IN_MILLISECONDS, this),
      startButton(START_BUTTON_PIN, BUTTON_DEBOUNCE_IN_MILLISECONDS, this),
      statusLedGreen(ledGreen, false, this),
      statusLedRed(ledRed, false, this),
      statusDisplay(i2cBus, lcdAddr, LCD_COLUMNS, LCD_ROWS, true, this),
      totalWeightInGrams(0.0f),
      isCalibrated(false),
      isRtcAvailable(false),
      isSleeping(false),
      currentCycle(CycleType::NORMAL),
      currentState(SystemState::STAND_BY),
      currentOperationMode(OperationMode::STAND_BY),
      lastActivityTime(0),
      cycleStartTime(0),
      waterOpenDurationInMilliseconds(0),
      detergentOpenDurationInMilliseconds(0),
      isWaterValveOpen(false),
      isDetergentValveOpen(false)
    {}

    /** @brief Starts buses, peripherals and schedulers. */
    bool start() {
        if (i2cBus.start(SMART_SENSE_I2C_CONFIGURATION) != I2cStatus::Ok) {
            Serial.println("[SmartSense] I2C bus startup failed.");
            return false;
        }

        if (!statusDisplay.start()) {
            Serial.println("[SmartSense] LCD startup failed.");
        } else {
            statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_ON_COMMAND);
        }

        isRtcAvailable = rtc.begin();
        if (!isRtcAvailable) {
            Serial.println("[SmartSense] RTC not found.");
        } else if (!rtc.isrunning()) {
            rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
        }

        if (!appendToBothSchedulers(&frontLoadCell, Sensor::MEASURE_DATA_REQUESTED_EVENT_IDENTIFIER, FALLING)) {
            Serial.println("[SmartSense] Failed to register load cell.");
            return false;
        }

        appendSensorToTriggeringScheduler(&cycleSelectorButton, Button::BUTTON_PRESSED_EVENT_IDENTIFIER, FALLING);
        appendSensorToTriggeringScheduler(&startButton, Button::BUTTON_PRESSED_EVENT_IDENTIFIER, FALLING);

        appendSensorToScheduler(this, TELEMETRY_TIMER_EVENT_IDENTIFIER, TELEMETRY_INTERVAL_IN_MILLISECONDS, 0);
        appendSensorToScheduler(this, INACTIVITY_TIMER_EVENT_IDENTIFIER, INACTIVITY_CHECK_INTERVAL_IN_MILLISECONDS, 0);
        appendSensorToScheduler(this, CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER, CYCLE_PROGRESS_INTERVAL_IN_MILLISECONDS, 0);

        calibrate();
        closeValves();
        updateLeds();
        updateLcd("SmartSense", "Ready. Standby");

        return initializeAsynchronousEngine(ASYNC_ENGINE_QUEUE_DEPTH);
    }

    /** @brief Tares the load cell. */
    void calibrate() {
        frontLoadCell.tare();
        isCalibrated = true;
        lastActivityTime = millis();
    }

    /** @brief Central event handler. */
    void on(Event event) override {
        if (!isCalibrated) return;

        if (event.identifier == Sensor::DATA_READ_EVENT_IDENTIFIER) {
            handleWeightReading();
        } else if (event.identifier == Button::BUTTON_PRESSED_EVENT_IDENTIFIER &&
                   event.sourceId == CYCLE_SELECTOR_BUTTON_PIN) {
            if (currentState == SystemState::ACTIVE) return;
            wakeUp();
            if (currentCycle == CycleType::DELICATES) currentCycle = CycleType::NORMAL;
            else if (currentCycle == CycleType::NORMAL) currentCycle = CycleType::HEAVY_DUTY;
            else currentCycle = CycleType::DELICATES;
            updateLcd("Cycle:", getCycleName());
        } else if (event.identifier == Button::BUTTON_PRESSED_EVENT_IDENTIFIER &&
                   event.sourceId == START_BUTTON_PIN) {
            if (currentState == SystemState::WAITING_START) {
                wakeUp();
                startCycle();
            }
        } else if (event.identifier == TELEMETRY_TIMER_EVENT_IDENTIFIER) {
            sendTelemetry();
        } else if (event.identifier == CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER) {
            updateCycleProgress();
        } else if (event.identifier == INACTIVITY_TIMER_EVENT_IDENTIFIER) {
            const bool isIdle = (currentState != SystemState::ACTIVE);
            const bool hasTimedOut = (millis() - lastActivityTime > STAND_BY_TIMEOUT_IN_MILLISECONDS);
            if (isIdle && hasTimedOut && !isSleeping) enterStandBy();
        }
    }
};

// ==========================================================================
// 4. SETUP AND LOOP
// ==========================================================================

static SmartSenseLoadManager* smartSenseApplication = nullptr;

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    delay(BOOT_DELAY_IN_MILLISECONDS);

    Serial.println("==================================================");
    Serial.printf(" %s - %s\n", COMPANY_NAME, PRODUCT_NAME);
    Serial.printf(" Developer: %s | NRC: %s\n", DEVELOPER_NAME, COURSE_NRC);
    Serial.println("==================================================");

    Device::setFirmwareVersion(FIRMWARE_VERSION);

    smartSenseApplication = new SmartSenseLoadManager(
        FRONT_LOAD_CELL_DATA_PIN, FRONT_LOAD_CELL_CLOCK_PIN,
        WATER_VALVE_PIN, DETERGENT_VALVE_PIN,
        LED_GREEN_PIN, LED_RED_PIN,
        LCD_I2C_ADDRESS);

    if (smartSenseApplication->start()) {
        Serial.println("[System Boot] SmartSense active.");
    } else {
        Serial.println("[SmartSense] Startup failed.");
    }
}

void loop() {
    // No behavior here: the ModestIoT engine runs asynchronously.
    vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_IN_MILLISECONDS));
}