#include <Arduino.h>
#include <ModestIoT.h>       // Framework IoT: Device, Sensor, Actuator, schedulers, Button, Led, ServoMotor, Buzzer, LCD, LoadCell...
#include <ArduinoJson.h>     // Para serializar la telemetría a JSON
#include "RTClib.h"          // Driver del RTC DS1307 (reloj de tiempo real)

// ============================================================================
// PINES (mapeo físico ESP32 <-> periféricos, debe coincidir con diagram.json)
// ============================================================================
static const int LOAD_CELL_DATA_PIN           = 32;   // HX711 DT  (dato)
static const int LOAD_CELL_CLOCK_PIN          = 33;   // HX711 SCK (reloj)
static const int WATER_VALVE_PIN              = 13;   // Servo válvula de agua
static const int DETERGENT_VALVE_PIN          = 12;   // Servo válvula de detergente
static const int BUZZER_PIN                   = 25;   // Buzzer (alarma/sirena)
static const int LCD_COLUMNS                  = 16;   // LCD 16x2
static const int CYCLE_SELECTOR_BUTTON_PIN    = 26;   // Botón "CYCLE"
static const int START_BUTTON_PIN             = 27;   // Botón "START"
static const int LCD_ROWS                     = 2;    // LCD 16x2
static const int LCD_I2C_ADDRESS              = 0x27; // Dirección I2C típica del PCF8574 del LCD
static const int LED_GREEN_PIN                = 2;    // LED verde (estado activo)
static const int LED_RED_PIN                  = 14;   // LED rojo  (estado error)

// ============================================================================
// IDENTIFICADORES DE EVENTOS
// Cada timer interno se registra en el scheduler con un ID numérico.
// Al recibirlos en on(Event) se distinguen por este ID.
// IMPORTANTE: cada timer debe tener un ID ÚNICO.
// ============================================================================
static const int TELEMETRY_TIMER_EVENT_IDENTIFIER       = 100; // Envía JSON cada 5 s
static const int INACTIVITY_TIMER_EVENT_IDENTIFIER      = 101; // Revisa si debe dormir
static const int SIREN_TIMER_EVENT_IDENTIFIER           = 102; // Avanza la sirena
static const int CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER  = 103; // Revisa avance del ciclo (cierra válvulas)

// ============================================================================
// LÍMITES DE CARGA (celda de carga)
// ============================================================================
static const float MAXIMUM_WEIGHT_IN_GRAMS        = 12000.0f; // Fondo de escala del HX711
static const float MINIMUM_WEIGHT_IN_GRAMS        = 500.0f;   // Peso mínimo representable
static const float MINIMUM_VALID_WEIGHT_IN_KG     = 0.8f;     // Debajo de esto: "sin carga"
static const long  MINIMUM_RAW_VALUE              = 0;        // Valor crudo mínimo del ADC
static const long  FRONT_LEFT_WOKWI_MAXIMUM_RAW_VALUE = 21000; // Fondo de escala del HX711 en Wokwi
static const int   LOAD_CELL_FILTER_DEPTH         = 5;        // Media móvil de 5 muestras
static const float GRAMS_PER_KILOGRAM             = 1000.0f;  // Conversión g -> kg
static const float MAXIMUM_VALID_WEIGHT_IN_KG     = 10.0f;    // Por encima: error

// ============================================================================
// TIEMPOS
// ============================================================================
static const int           ASYNC_ENGINE_QUEUE_DEPTH                  = 16;    // Cola del motor asíncrono
static const unsigned long SAMPLING_INTERVAL_IN_MILLISECONDS         = 500;   // Cada cuánto medir peso
static const int           TIMER_GROUP_INDEX                         = 0;     // Grupo de timers ESP32
static const unsigned long INACTIVITY_CHECK_INTERVAL_IN_MILLISECONDS = 1000;  // Cada 1 s revisa inactividad
static const unsigned long TELEMETRY_INTERVAL_IN_MILLISECONDS        = 5000;  // Cada 5 s manda JSON
static const unsigned long STAND_BY_TIMEOUT_IN_MILLISECONDS          = 30000; // 30 s sin actividad -> dormir
static const unsigned long MAIN_LOOP_DELAY_IN_MILLISECONDS           = 60000; // loop() casi vacío
static const unsigned long BOOT_DELAY_IN_MILLISECONDS                = 1000;  // Espera al arrancar
static const unsigned long NO_CLOTHES_LED_DURATION_MS                = 10000; // Duración del aviso LED "sin ropa"
static const unsigned long CYCLE_PROGRESS_INTERVAL_IN_MILLISECONDS   = 100;   // Cada cuánto revisar avance del ciclo

// Parámetros de la sirena (barrido triangular de frecuencia)
static constexpr unsigned long SIREN_STEP_INTERVAL_MS     = 150;                 // Cada 150 ms cambia tono
static constexpr int           SIREN_LOW_FREQUENCY_HZ     = 800;                 // Tono grave
static constexpr int           SIREN_HIGH_FREQUENCY_HZ    = 1800;                // Tono agudo
static constexpr unsigned int  SIREN_STEPS_PER_SWEEP      = 5;                   // Pasos subida/bajada
static constexpr unsigned long SIREN_TONE_DURATION_MS     = SIREN_STEP_INTERVAL_MS - 5; // Pequeño gap

static const unsigned long BUTTON_DEBOUNCE_IN_MILLISECONDS = 250; // Anti-rebote de botones
static const float         MILLILITERS_PER_LITER           = 1000.0f; // Conversión ml -> L
static const float         MILLISECONDS_PER_SECOND         = 1000.0f; // Conversión s  -> ms

// Caudales fijos de las válvulas (para calcular cuánto tiempo abrirlas)
static const float WATER_FLOW_RATE_LITERS_PER_SECOND     = 0.5f;  // 0.5 L/s de agua
static const float DETERGENT_FLOW_RATE_LITERS_PER_SECOND = 0.05f; // 0.05 L/s de detergente

// ============================================================================
// TAMAÑOS DE BUFFERS
// ============================================================================
static const int DATE_TEXT_BUFFER_SIZE = 20;  // "YYYY-MM-DD HH:MM:SS" + '\0'
static const int JSON_DOCUMENT_CAPACITY = 512; // Capacidad del StaticJsonDocument

// ============================================================================
// CLAVES JSON (telemetría)
// ============================================================================
static const char* const KEY_MAC             = "deviceMacAddress";
static const char* const KEY_LOAD_WEIGHT     = "loadWeitghtInKg"; // (typo intencional)
static const char* const KEY_DETERGENT_ANGLE = "detergentValveAngle";
static const char* const KEY_WATER_ANGLE     = "waterValveAngle";
static const char* const KEY_SYSTEM_STATE    = "systemState";
static const char* const KEY_CREATED_AT      = "createdAt";
static const char* const KEY_CYCLE           = "Cycle";

// ============================================================================
// OTROS
// ============================================================================
static const char* const FIRMWARE_VERSION    = "SSD-808 FW 1.0.0";
static const char* const DEVICE_MAC_ADDRESS  = "18:73:A4:CF:12:34";

// ============================================================================
// PARÁMETROS DE LOS CICLOS (tabla alpha/k)
//   alpha = constante de detergente (ml por kg)
//   k     = factor de agua (L por kg)
// ============================================================================
static const float DETERGENT_CONSTANT_DELICATES = 5.0f;  // alpha Delicates
static const float WATER_FACTOR_DELICATES       = 6.0f;  // k     Delicates
static const float DETERGENT_CONSTANT_NORMAL    = 10.0f; // alpha Normal
static const float WATER_FACTOR_NORMAL          = 4.0f;  // k     Normal
static const float DETERGENT_CONSTANT_HEAVY     = 15.0f; // alpha Heavy Duty
static const float WATER_FACTOR_HEAVY           = 3.0f;  // k     Heavy Duty

// ============================================================================
// ENUMS DE ESTADO
// ============================================================================
enum class SystemState  { STAND_BY, ACTIVE, WAITING_START, ERROR }; // Estado global
enum class CycleType    { DELICATES, NORMAL, HEAVY_DUTY };          // Tipo de ciclo
enum class OperationMode{ STAND_BY, ACTIVE };                       // Modo operativo

// Configuración del bus I2C (SDA=21, SCL=22, 100 kHz) para LCD
static const I2cBusConfiguration SMART_SENSE_I2C_CONFIGURATION{21, 22, 100000};

// ============================================================================
// CLASE PRINCIPAL
// Hereda de Device (ModestIoT) para poder recibir eventos en on(Event).
// ============================================================================
class SmartSenseDevice : public Device {
  private:
    // --- Periféricos (composición) ---
    ArduinoI2cBus       i2cBus;            // Bus I2C compartido
    LoadCellAmplifier   frontLoadCell;     // HX711 + celda
    ServoMotor          waterValve;        // Válvula de agua
    ServoMotor          detergentValve;    // Válvula de detergente
    Buzzer              alarmBuzzer;       // Buzzer
    Button              cycleSelectorButton;
    Button              startButton;
    CharacterLcdDisplay statusDisplay;     // LCD 16x2 I2C
    Led                 statusLedGreen;
    Led                 statusLedRed;
    RTC_DS1307          rtc;               // Reloj DS1307

    // --- Estado interno ---
    bool isCalibrated    = false; // ¿Ya se hizo tare()?
    bool isRtcAvailable  = false; // ¿Se detectó el RTC?
    float totalWeightInGrams = 0.0f; // Última lectura del HX711

    bool intrusionAlarm = false;  // Reservado (bloquea tones si true)
    SystemState  currentState  = SystemState::STAND_BY;
    CycleType    currentCycle  = CycleType::NORMAL;
    OperationMode currentOperationMode = OperationMode::STAND_BY;

    bool isSleeping          = false; // Pantalla apagada por inactividad
    bool isWaterValveOpen    = false;
    bool isDetergentValveOpen= false;
    bool noClothesWarningActive = false;  // Aviso "sin ropa" (LED 10 s)

    unsigned long lastActivityTime = 0; // Para el timeout de inactividad
    unsigned int  sirenStep        = 0; // Fase actual del barrido de sirena

    unsigned long waterOpenDurationInMilliseconds     = 0; // Calculado en startCycle()
    unsigned long detergentOpenDurationInMilliseconds = 0;
    unsigned long cycleStartTime = 0; // Marca de inicio del ciclo activo
    unsigned long noClothesWarningStartTime  = 0;  // Cuándo empezó el aviso "sin ropa"

    // -------------------- Helpers privados --------------------

    // Peso actual en kg (a partir de gramos)
    float getWeightInKg() const { return totalWeightInGrams / GRAMS_PER_KILOGRAM; }

    // Cambia el estado y refresca LEDs en un solo paso
    void setState(SystemState newState) {
        currentState = newState;
        updateLeds();
    }

    // Pinta las dos líneas del LCD de una sola vez
    void updateLcd(const char* line1, const char* line2) {
        statusDisplay.setLineBuffer(0, line1);
        statusDisplay.setLineBuffer(1, line2);
        statusDisplay.handle(CharacterLcdDisplay::UPDATE_TEXT_COMMAND);
    }

    // LED rojo = ERROR; LED verde = ACTIVE; resto apagados
    void updateLeds() {
      const bool isError  = (currentState == SystemState::ERROR);
      const bool isActive = (currentState == SystemState::ACTIVE);
      statusLedRed.handle  (isError  ? Led::TURN_ON_COMMAND : Led::TURN_OFF_COMMAND);
      statusLedGreen.handle(isActive ? Led::TURN_ON_COMMAND : Led::TURN_OFF_COMMAND);
    }

    // Revisa si ya pasaron los 10 s del aviso "sin ropa".
    // Si es así, apaga el flag y restaura los LEDs al estado lógico actual.
    // Se llama desde el timer de inactividad (cada 1 s).
    void updateNoClothesWarning() {
      if (!noClothesWarningActive) return;
        if (millis() - noClothesWarningStartTime >= NO_CLOTHES_LED_DURATION_MS) {
          noClothesWarningActive = false;
          updateLeds();   // restaura LEDs según estado actual
          Serial.println("[Warning] No-clothes LED off");
      }
    }

    // Aviso "sin ropa": activa LED rojo + pitido + mensaje LCD
    // Marca el timestamp para que updateNoClothesWarning() lo apague a los 10 s
    void showNoClothesWarning() {
      noClothesWarningActive = true;
      noClothesWarningStartTime = millis();

      // Enciende el LED rojo (o el que prefieras para aviso)
      statusLedRed.handle(Led::TURN_ON_COMMAND); // Enciende rojo

      updateLcd("No clothes", "Add load first");
      playTone(1500, 120);
      Serial.println("[Start] No clothes detected");
      lastActivityTime = millis();
    }

    // Registra actividad y despierta la pantalla si estaba dormida
    void wakeUp() {
        lastActivityTime = millis();
        if (isSleeping) {
            isSleeping = false;
            statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_ON_COMMAND);
        }
    }

    // Cierra ambas válvulas (posición mínima = cerrada)
    void closeValves() {
      waterValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
      detergentValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
      isWaterValveOpen = false;
      isDetergentValveOpen = false;
    }

    // Estado dormido: válvulas cerradas, LCD apagado, buzzer callado
    void enterStandBy() {
        isSleeping = true;
        currentOperationMode = OperationMode::STAND_BY;
        closeValves();
        setState(SystemState::STAND_BY);
        updateLcd("Standby", "No load");
        statusDisplay.handle(CharacterLcdDisplay::TURN_BACKLIGHT_OFF_COMMAND);
        silenceBuzzer();
        Serial.println("[State] STAND_BY");
    }

    // Estado de error: cierra válvulas, muestra mensaje y arranca sirena
    void enterError(const char* line1, const char* line2) {
      currentOperationMode = OperationMode::STAND_BY;
      closeValves();
      setState(SystemState::ERROR);
      updateLcd(line1, line2);
      soundSiren();
      Serial.println("[State] ERROR");
    }

    // Nombre legible del ciclo actual
    const char* getCycleName() const {
        switch (currentCycle) {
            case CycleType::DELICATES: return "Delicates";
            case CycleType::NORMAL:    return "Normal";
            default:                   return "Heavy Duty";
        }
    }

    // Nombre legible del estado actual (para telemetría)
    const char* getStateName() const {
        switch (currentState) {
            case SystemState::STAND_BY:      return "STAND_BY";
            case SystemState::ACTIVE:        return "ACTIVE";
            case SystemState::WAITING_START: return "WAITING_START";
            default:                         return "ERROR";
        }
    }

    // Construye y envía por Serial un JSON con el estado del sistema
    void sendTelemetry() {
      char dateText[DATE_TEXT_BUFFER_SIZE] = "N/A";
      if (isRtcAvailable) {
        const DateTime now = rtc.now();
        snprintf(dateText, sizeof(dateText), "%04d-%02d-%02d %02d:%02d:%02d",
                 now.year(), now.month(), now.day(),
                 now.hour(), now.minute(), now.second());
      }

      StaticJsonDocument<JSON_DOCUMENT_CAPACITY> doc;
      doc[KEY_MAC]             = DEVICE_MAC_ADDRESS;
      doc[KEY_LOAD_WEIGHT]     = getWeightInKg();
      doc[KEY_DETERGENT_ANGLE] = detergentValve.getCurrentActiveAngleInDegrees();
      doc[KEY_WATER_ANGLE]     = waterValve.getCurrentActiveAngleInDegrees();
      doc[KEY_SYSTEM_STATE]    = getStateName();
      doc[KEY_CREATED_AT]      = dateText;
      doc[KEY_CYCLE]           = getCycleName();

      String jsonString;
      serializeJson(doc, jsonString);
      Serial.println(jsonString);
    }

    // Tono simple (bloqueado si hay intrusión activa)
    void playTone(int frequencyInHertz, unsigned long durationInMilliseconds) {
        if (intrusionAlarm) return;
        alarmBuzzer.setTone(frequencyInHertz, durationInMilliseconds);
        alarmBuzzer.handle(Buzzer::PLAY_TONE_COMMAND);
    }

    // Barrido triangular de frecuencia (sube y baja) para la sirena
    void soundSiren() {
        const unsigned int step = sirenStep % (2 * SIREN_STEPS_PER_SWEEP); // Fase 0..2N-1
        const unsigned int rise = (step <= SIREN_STEPS_PER_SWEEP)          // Subida 0..N
                                  ? step
                                  : (2 * SIREN_STEPS_PER_SWEEP - step);    // Bajada N..0
        const int frequency = SIREN_LOW_FREQUENCY_HZ +
                              ((SIREN_HIGH_FREQUENCY_HZ - SIREN_LOW_FREQUENCY_HZ)
                               * static_cast<int>(rise)) / static_cast<int>(SIREN_STEPS_PER_SWEEP);

        alarmBuzzer.setTone(frequency, SIREN_TONE_DURATION_MS);
        alarmBuzzer.handle(Buzzer::PLAY_TONE_COMMAND);
        sirenStep++; // Avanza fase
    }

    // Refresca la línea del LCD con el ciclo actual
    void refreshCycleDisplay() {
      updateLcd("Cycle:", getCycleName());
    }

    // Apaga el buzzer salvo que haya intrusión activa
    void silenceBuzzer() {
        if (!intrusionAlarm) alarmBuzzer.handle(Buzzer::TURN_OFF_COMMAND);
    }

    // Lógica principal al recibir una nueva lectura de peso.
    //  - Peso > máximo        -> ERROR
    //  - Peso >= mínimo válido -> WAITING_START (si estaba en STAND_BY/ERROR)
    //  - Peso < mínimo válido  -> STAND_BY (si estaba en WAITING_START/ERROR)
    void handleWeightReading() {
      totalWeightInGrams = frontLoadCell.getWeightInGrams();
      const float weightKg = getWeightInKg();

      if (weightKg > MAXIMUM_VALID_WEIGHT_IN_KG) {
        wakeUp();
        if (currentState != SystemState::ERROR) enterError("ERROR: weight", "out of range");
      } else if (weightKg >= MINIMUM_VALID_WEIGHT_IN_KG) {
        if (currentState == SystemState::STAND_BY || currentState == SystemState::ERROR) {
            wakeUp();
            setState(SystemState::WAITING_START);
            Serial.println("[State] WAITING_START");
        }
      } else if (currentState == SystemState::WAITING_START || currentState == SystemState::ERROR) {
          lastActivityTime = millis();
          setState(SystemState::STAND_BY);
          Serial.println("[State] STAND_BY (no load)");
      }
    }

    // Revisa el avance del ciclo y cierra válvulas cuando toca.
    // Se llama cada CYCLE_PROGRESS_INTERVAL_IN_MILLISECONDS (100 ms) desde on().
    void updateCycleProgress() {

      if (currentState != SystemState::ACTIVE) return;

      const unsigned long elapsed = millis() - cycleStartTime;
      
      if (isWaterValveOpen && elapsed >= waterOpenDurationInMilliseconds) {
        waterValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
        isWaterValveOpen = false;
      }

      if (isDetergentValveOpen && elapsed >= detergentOpenDurationInMilliseconds) {
        detergentValve.handle(ServoMotor::LOCK_TO_MINIMUM_LIMIT_COMMAND);
        isDetergentValveOpen = false;
      }

      if (!isWaterValveOpen && !isDetergentValveOpen) {
        currentOperationMode = OperationMode::STAND_BY;
        lastActivityTime = millis();
        setState(SystemState::WAITING_START);
        updateLcd("Cycle complete", "START to repeat");
      }

    }

    // Inicia el ciclo activo: calcula agua/detergente y abre válvulas
    void startCycle() {
      const float weightKg = getWeightInKg();
      if (weightKg < MINIMUM_VALID_WEIGHT_IN_KG || weightKg > MAXIMUM_VALID_WEIGHT_IN_KG) {
          enterError("ERROR: weight", "out of range");
          return;
      }

      float alpha = 0.0f; // Detergente: ml por kg
      float k     = 0.0f; // Agua:       L  por kg

      switch (currentCycle) {
        case CycleType::DELICATES:  alpha = DETERGENT_CONSTANT_DELICATES; k = WATER_FACTOR_DELICATES; break;
        case CycleType::NORMAL:     alpha = DETERGENT_CONSTANT_NORMAL;    k = WATER_FACTOR_NORMAL;    break;
        case CycleType::HEAVY_DUTY: alpha = DETERGENT_CONSTANT_HEAVY;     k = WATER_FACTOR_HEAVY;     break;
      }

      const float detergentVolumeMl = alpha * weightKg; // ml
      const float waterVolumeL      = k     * weightKg; // L

      const float detergentTimeSec = (detergentVolumeMl / MILLILITERS_PER_LITER)
                                     / DETERGENT_FLOW_RATE_LITERS_PER_SECOND;
      const float waterTimeSec     = waterVolumeL / WATER_FLOW_RATE_LITERS_PER_SECOND;

      waterOpenDurationInMilliseconds     = (unsigned long)(waterTimeSec     * MILLISECONDS_PER_SECOND);
      detergentOpenDurationInMilliseconds = (unsigned long)(detergentTimeSec * MILLISECONDS_PER_SECOND);

      Serial.printf("[Cycle] %s | Weight: %.2f kg | Water: %.2f L (%.2f s) | Detergent: %.2f ml (%.2f s)\n",
                    getCycleName(), weightKg, waterVolumeL, waterTimeSec,
                    detergentVolumeMl, detergentTimeSec);

      currentOperationMode = OperationMode::ACTIVE;
      setState(SystemState::ACTIVE);
      updateLcd("Cycle ACTIVE", "Filling...");

      cycleStartTime = millis();
      waterValve.handle(ServoMotor::LOCK_TO_MAXIMUM_LIMIT_COMMAND);     // Abrir agua
      detergentValve.handle(ServoMotor::LOCK_TO_MAXIMUM_LIMIT_COMMAND); // Abrir detergente
      playTone(2000, 500); // Pitido de confirmación
      isWaterValveOpen = true;
      isDetergentValveOpen = true;
    }

  public:
  // Constructor: inicializa todos los periféricos pasándoles pines/parámetros.
  // El `this` final registra la clase como handler de eventos de cada sensor.
  SmartSenseDevice(int FrontDataPin, int FrontClockPin, int buzzerPin, uint8_t lcdAddr,
                   int waterPin, int detergentPin, int ledGreen, int ledRed,
                   int buttonStart, int buttonCylce) :
  Device(SAMPLING_INTERVAL_IN_MILLISECONDS, TIMER_GROUP_INDEX),
  i2cBus(),
  frontLoadCell(FrontDataPin, FrontClockPin,
                MINIMUM_WEIGHT_IN_GRAMS, MAXIMUM_WEIGHT_IN_GRAMS,
                MINIMUM_RAW_VALUE, FRONT_LEFT_WOKWI_MAXIMUM_RAW_VALUE,
                LOAD_CELL_FILTER_DEPTH, this),
  alarmBuzzer(buzzerPin, this),
  statusDisplay(i2cBus, lcdAddr, LCD_COLUMNS, LCD_ROWS, true, this),
  waterValve(waterPin, 0, this),
  detergentValve(detergentPin, 0, this),
  statusLedGreen(ledGreen, false, this),
  statusLedRed(ledRed, false, this),
  cycleSelectorButton(buttonCylce, BUTTON_DEBOUNCE_IN_MILLISECONDS, this),
  startButton(buttonStart, BUTTON_DEBOUNCE_IN_MILLISECONDS, this)
  {}

  // Inicialización: I2C, LCD, RTC, registro de sensores/timers, calibración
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
      // Si el RTC perdió la hora, la ajustamos a la hora de compilación
      rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    }

    // La celda se registra en ambos schedulers (medición + eventos)
    if (!appendToBothSchedulers(&frontLoadCell,
                                Sensor::MEASURE_DATA_REQUESTED_EVENT_IDENTIFIER,
                                FALLING)) {
      Serial.println("[SmartSense] Failed to register load cell.");
      return false;
    }

    // Botones: flanco de bajada (pulsación = LOW por pull-up)
    appendSensorToTriggeringScheduler(&cycleSelectorButton, Button::BUTTON_PRESSED_EVENT_IDENTIFIER, FALLING);
    appendSensorToTriggeringScheduler(&startButton,         Button::BUTTON_PRESSED_EVENT_IDENTIFIER, FALLING);

    // Timers periódicos
    appendSensorToScheduler(this, TELEMETRY_TIMER_EVENT_IDENTIFIER,  TELEMETRY_INTERVAL_IN_MILLISECONDS,  0);
    appendSensorToScheduler(this, INACTIVITY_TIMER_EVENT_IDENTIFIER, INACTIVITY_CHECK_INTERVAL_IN_MILLISECONDS, 0);
    appendSensorToScheduler(this, SIREN_TIMER_EVENT_IDENTIFIER,      SIREN_STEP_INTERVAL_MS,               0);
    appendSensorToScheduler(this, CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER, CYCLE_PROGRESS_INTERVAL_IN_MILLISECONDS, 0);

    updateLcd("SmartSense", "Ready. Standby");
    calibrate();
    closeValves();
    updateLeds();

    return initializeAsynchronousEngine(ASYNC_ENGINE_QUEUE_DEPTH);
  }

  // Tara la celda y marca tiempo de actividad
  void calibrate() {
      frontLoadCell.tare();
      isCalibrated = true;
      lastActivityTime = millis();
  }

  // Callback único de eventos (sensores, botones y timers)
  void on(Event event) override {
    if (!isCalibrated) return;

    // 1) Nueva lectura de peso desde el HX711
    if (event.identifier == Sensor::DATA_READ_EVENT_IDENTIFIER) {
        handleWeightReading();

    // 2) Pulsación del botón CYCLE: rota DELICATES -> NORMAL -> HEAVY_DUTY
    } else if (event.identifier == Button::BUTTON_PRESSED_EVENT_IDENTIFIER &&
               event.sourceId == CYCLE_SELECTOR_BUTTON_PIN) {
       if (currentState == SystemState::ACTIVE) return; // No cambiar mientras lava
       wakeUp();
       if      (currentCycle == CycleType::DELICATES) currentCycle = CycleType::NORMAL;
       else if (currentCycle == CycleType::NORMAL)    currentCycle = CycleType::HEAVY_DUTY;
       else                                           currentCycle = CycleType::DELICATES;
       refreshCycleDisplay();

    // 3) Pulsación del botón START: solo si hay carga esperando
    } else if (event.identifier == Button::BUTTON_PRESSED_EVENT_IDENTIFIER &&
               event.sourceId == START_BUTTON_PIN) {
        
        wakeUp();  // siempre despertar pantalla al pulsar

        const float weightKg = getWeightInKg();
        const bool hasEnoughLoad = (weightKg >= MINIMUM_VALID_WEIGHT_IN_KG);

        if (!hasEnoughLoad) {
            // Sin ropa: aviso + pitido
            showNoClothesWarning();
        } else if (currentState == SystemState::WAITING_START) {
            // Hay ropa y estamos esperando START → arrancar
            startCycle();

        } else {
            // Hay ropa pero no aplica (ACTIVE, ERROR, etc.)
            Serial.println("[Start] Ignored: not waiting start");
        }
    // 4) Timer de telemetría: envía JSON cada 5 s
    } else if (event.identifier == TELEMETRY_TIMER_EVENT_IDENTIFIER) {
       sendTelemetry();
    // 5) Timer de avance del ciclo: revisa si hay que cerrar válvulas
    } else if (event.identifier == CYCLE_PROGRESS_TIMER_EVENT_IDENTIFIER) {
        updateCycleProgress();
    // 6) Timer de inactividad: dormir tras 30 s sin actividad
    }
     else if (event.identifier == INACTIVITY_TIMER_EVENT_IDENTIFIER) {
        updateNoClothesWarning(); // 10 segundos se apaga el led de sin ropa
        const bool isIdle      = (currentState != SystemState::ACTIVE);
        const bool hasTimedOut = (millis() - lastActivityTime > STAND_BY_TIMEOUT_IN_MILLISECONDS);
        if (isIdle && hasTimedOut && !isSleeping) enterStandBy();

    // 7) Timer de sirena: avanza el barrido de tono sólo en ERROR
    } else if (event.identifier == SIREN_TIMER_EVENT_IDENTIFIER) {
        if (currentState == SystemState::ERROR) soundSiren();
        else                                    silenceBuzzer();
    } 
  }
};

// Instancia global (se crea en setup con new)
static SmartSenseDevice* smartSenseApplication = nullptr;

void setup() {
  Serial.begin(115200);
  delay(BOOT_DELAY_IN_MILLISECONDS);

  Device::setFirmwareVersion(FIRMWARE_VERSION);

  smartSenseApplication = new SmartSenseDevice(
        LOAD_CELL_DATA_PIN, LOAD_CELL_CLOCK_PIN, BUZZER_PIN, LCD_I2C_ADDRESS,
        WATER_VALVE_PIN, DETERGENT_VALVE_PIN, LED_GREEN_PIN, LED_RED_PIN,
        START_BUTTON_PIN, CYCLE_SELECTOR_BUTTON_PIN);

  if (smartSenseApplication->start()) {
        Serial.println("[System Boot] SmartSense active.");
  } else {
      Serial.println("[SmartSense] Startup failed.");
  }
}

void loop() {
  // Todo el trabajo ocurre en el motor asíncrono (timers/schedulers).
  // El loop sólo duerme para no consumir CPU.
  vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_DELAY_IN_MILLISECONDS));
}
