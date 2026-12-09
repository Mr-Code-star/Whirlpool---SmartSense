# SmartSense Load Manager

Prototipo IoT para el caso **Whirlpool** (Examen Final, 1ASI0572 – Desarrollo de Soluciones IoT, NRC 17757).

Un **ESP32** mide el peso de la ropa de una lavadora y calcula cuánta **agua** y cuánto **detergente** hay que dosificar, abriendo dos válvulas (servos) el tiempo justo. Todo se simula en **Wokwi** y está programado en **Arduino Sketch (C++)** con programación orientada a objetos sobre el framework **ModestIoT**.

**Autor:** [TU NOMBRE Y APELLIDO]

---

## 1. ¿Qué hace?

1. Detecta que hay ropa en el tambor (sensor de peso).
2. El usuario elige el tipo de ciclo (*Delicates*, *Normal* o *Heavy Duty*).
3. Al presionar **Start**, calcula el agua y el detergente según el peso y el ciclo.
4. Abre cada válvula el tiempo necesario y luego la cierra.
5. Informa todo por pantalla LCD, LEDs y un reporte JSON por consola cada 5 segundos.
6. Si no hay actividad por 30 s, entra en ahorro de energía (*stand by*).
7. Si el peso está fuera de límites, cierra las válvulas y enciende una alerta.

---

## 2. Componentes (hardware simulado)

| Componente | Función | Pin ESP32 |
|---|---|---|
| ESP32 DevKit C v4 | Microcontrolador | – |
| HX711 + celda de carga | Mide el peso (0.5 a 12 kg) | DT = 5, SCK = 4 |
| Servo (agua fría) | Válvula de agua | 13 |
| Servo (detergente) | Válvula de detergente | 12 |
| Botón Cycle Selector | Cambia el tipo de ciclo | 25 |
| Botón Start | Inicia el ciclo | 26 |
| LED verde (+ 220 Ω) | Ciclo en operación | 2 |
| LED rojo (+ 220 Ω) | Alerta / error | 14 |
| LCD 1602 (I2C, 0x27) | Muestra información | SDA = 21, SCL = 22 |
| RTC DS1307 (I2C) | Fecha y hora del reporte | SDA = 21, SCL = 22 |

> El LED rojo no usa el GPIO3 porque es el RX del puerto serie.

---

## 3. Cómo funciona

### 3.1 Cálculo de dosificación

Con `w` = peso en kg:

- Detergente: `V_detergente = α × w` (en ml)
- Agua: `V_agua = k × w` (en L)
- Tiempo de apertura de cada válvula: `t_open = volumen / flow rate`

| Ciclo | α detergente (ml/kg) | k agua (L/kg) |
|---|---|---|
| Delicates | 5 | 6.0 |
| Normal | 10 | 4.0 |
| Heavy Duty | 15 | 3.0 |

Caudales constantes: agua **0.5 L/s**, detergente **0.05 L/s**.

**Ejemplo:** ciclo *Normal* con 2 kg → detergente 20 ml (0.4 s abierto) y agua 8 L (16 s abierto).

### 3.2 Estados del sistema (`systemState`)

| Estado | Significado | LED |
|---|---|---|
| `STAND_BY` | Sin carga o inactividad. Válvulas cerradas. | Ninguno |
| `WAITING_START` | Hay carga válida, esperando el botón Start. | Ninguno |
| `ACTIVE` | Procesando el ciclo (llenado y dosificación). | Verde |
| `ERROR` | Peso fuera de límites. Válvulas cerradas de inmediato. | Rojo |

### 3.3 Modos de operación (`operationMode`)

- `ACTIVE`: mientras se procesa un ciclo.
- `STAND_BY`: el resto del tiempo. Tras 30 s sin actividad se apaga el backlight de la LCD y se cierran las válvulas.

### 3.4 Flujo de uso

```
STAND_BY ──(peso ≥ 0.5 kg)──► WAITING_START ──(Start)──► ACTIVE
    ▲                              │   ▲                     │
    │                              │   └──(ciclo terminado)──┘
    └──(sin carga / 30 s inactivo)─┘
                 
 Peso > 12 kg ──► ERROR ──(peso válido)──► WAITING_START
```

### 3.5 Reporte de estado (cada 5 s por consola)

```json
{
  "deviceMacAddress": "18:73:A4:CF:12:34",
  "operationMode": "ACTIVE",
  "loadWeitghtInKg": 2.0,
  "detergentValveAngle": 180,
  "waterValveAngle": 180,
  "systemState": "ACTIVE",
  "createdAt": "2026-07-14 10:30:15"
}
```

La clave `loadWeitghtInKg` se escribe tal como aparece en el enunciado.

Al iniciar, la consola muestra la información de la empresa y del desarrollador.

---

## 4. Estructura del código

Archivo principal: `sketch.ino`. Se arma con estos bloques:

| Bloque | Contenido |
|---|---|
| **1. Constantes** | Pines, límites de peso, constantes de ciclo, caudales, tiempos, claves JSON. Evita *magic numbers* y *magic strings*. |
| **2. Enumeraciones** | `CycleType`, `SystemState`, `OperationMode`. |
| **3. Clase `SmartSenseLoadManager`** | Hereda de `Device` de ModestIoT. Contiene sensores, actuadores y la lógica. |
| **4. `setup()` / `loop()`** | `setup()` crea el dispositivo y lo inicia. `loop()` no tiene lógica, solo una pausa. |

### Clases de ModestIoT usadas

| Clase | Rol |
|---|---|
| `Device` | Base del dispositivo; coordina eventos y temporizadores. |
| `LoadCellAmplifier` | Sensor de peso (HX711). |
| `ServoMotor` | Actuador de cada válvula. |
| `Button` | Sensor de los botones Cycle y Start. |
| `Led` | Actuador de los LED verde y rojo. |
| `CharacterLcdDisplay` | Actuador de la pantalla LCD. |
| `ArduinoI2cBus` | Bus I2C compartido por LCD y RTC. |

### Métodos principales de `SmartSenseLoadManager`

| Método | Qué hace |
|---|---|
| `start()` | Inicia I2C, LCD, RTC, registra sensores y temporizadores. |
| `on(Event)` | Maneja todos los eventos: lectura de peso, botones y temporizadores. |
| `handleWeightReading()` | Cambia de estado según el peso leído. |
| `startCycle()` | Valida el peso, calcula volúmenes y tiempos, abre válvulas. |
| `updateCycleProgress()` | Cierra cada válvula al cumplirse su `t_open`. |
| `enterStandBy()` / `wakeUp()` | Ahorro de energía y reactivación. |
| `enterError()` | Cierra válvulas y enciende la alerta. |
| `updateLeds()` / `updateLcd()` | Salidas visuales. |
| `sendTelemetry()` | Imprime el JSON de estado. |

### Eventos y temporizadores

| Evento | Frecuencia | Uso |
|---|---|---|
| Lectura del HX711 | 500 ms | Actualizar peso y estado |
| `TELEMETRY_TIMER` | 5 s | Enviar JSON |
| `INACTIVITY_TIMER` | 1 s | Revisar los 30 s de inactividad |
| `CYCLE_PROGRESS_TIMER` | 100 ms | Cerrar válvulas a tiempo |
| Botones | Al presionar | Cambiar ciclo / iniciar |

---

## 5. Archivos del proyecto

| Archivo | Descripción |
|---|---|
| `sketch.ino` | Código fuente del dispositivo. |
| `diagram.json` | Circuito de Wokwi (componentes y conexiones). |
| `libraries.txt` | Librerías usadas: ArduinoJson, RTClib, ModestIoT, etc. |
| `README.md` | Este documento. |

---

## 6. Cómo probarlo en Wokwi

1. Abre el proyecto y presiona **Start Simulation**.
2. Abre el monitor serie: verás el encabezado de la empresa y el reporte JSON cada 5 s.
3. Mueve el slider del HX711 por encima de **0.5 kg**. La LCD pide presionar START.
4. (Opcional) Presiona el botón **Cycle** para elegir Delicates, Normal o Heavy Duty.
5. Presiona **Start**: el LED verde se enciende, los servos se abren y la consola muestra el cálculo.
6. Cada válvula se cierra a su tiempo; al terminar, el verde se apaga y la LCD indica "Cycle complete".
7. Para ver el **LED rojo**, lleva el peso por encima del límite máximo (12 kg).
8. Para ver el **stand by**, deja el sistema 30 s sin tocar nada: se apaga el backlight.

---

## 7. Buenas prácticas aplicadas

- Programación orientada a objetos sobre ModestIoT (sensores, actuadores y eventos).
- Nombres de clases, métodos y constantes en inglés.
- Constantes nombradas en lugar de *magic numbers* y *magic strings*.
- Comentarios en inglés con convenciones **Doxygen** y bloque de título.
- Sin lógica de comportamiento en `loop()`.
- MAC Address personalizada, con prefijo basado en los últimos 4 dígitos del código de estudiante.