# egg-incubator-stm32

STM32F103C8 Blue Pill firmware for an automated egg incubator, developed with STM32CubeIDE and STM32 HAL.

## Build

Import this folder as an existing STM32CubeIDE project, then build and flash using your programming adapter. The `.ioc`, project configuration, startup code, linker script, CMSIS headers, and HAL drivers are included. Generated Debug/Release output and local backups are ignored by Git.

Application logic is in `Core/Src/main.c`.

## Pin assignments

| Pin | Function |
| --- | --- |
| PA0 | Humidity probe ADC1 channel 0 input |
| PA1 | Relay 1: heating light |
| PA2 | Relay 2: mist generator |
| PA3 | Relay 3: exhaust fan |
| PA4 | Relay 4: cooling/circulating fan |
| PB0 | Motor left relay |
| PB1 | Motor right relay |
| PB6 | BMP280 I2C1 SCL |
| PB7 | BMP280 I2C1 SDA |
| PA9 | USART1 TX to ESP32 GPIO16 |
| PA10 | USART1 RX from ESP32 GPIO17 |

Relay outputs are active-low. UART uses 115200 baud, 8 data bits, no parity, and one stop bit. Connect controller grounds together. PA0 must remain within the ADC supply/reference range, normally 0–3.3 V; use an appropriate divider for higher sensor outputs.

## Control

The board starts in manual mode with relay outputs OFF.

In autonomous mode:

- Heating turns ON at or below 37.2 degrees C and OFF at or above 37.8 degrees C. It retains its state between the thresholds.
- Estimated humidity is `ADC / 4095 * 100`. Mist turns ON below 58% and OFF at or above 58%.
- The cooling fan cycles 30 seconds ON and 30 seconds OFF, starting ON.
- Failed or stale temperature/ADC readings turn the corresponding automatic heater/mist output OFF. Stale timeout: 3 seconds.

Returning to manual turns the automatically managed outputs OFF. Manual commands for those outputs are ignored while autonomous mode is active. Exhaust fan control remains manual.

One motor command requests a 1.5-second movement, timed from relay activation. A one-second OFF interval precedes the next movement. Duplicate active/pending direction commands do not extend a movement.

## UART commands

Send newline-terminated commands:

```text
MODE:AUTO
MODE:MANUAL
RELAY:1:ON
RELAY:1:OFF
MOTOR:LEFT
MOTOR:RIGHT
MOTOR:STOP
```

Relay commands support IDs 1–4. Telemetry includes BMP280 temperature/pressure, PA0 ADC count/millivolts, and confirmed mode/output status.

## ESP32 dashboard

The matching ESP32 project is at https://github.com/mdJesan-08/egg-incubator-esp32.

## Measurement limits

The humidity percentage is an uncalibrated ADC scaling estimate, not calibrated relative humidity. ADC success does not prove the probe is connected or functioning. Calibration and physical validation are required before relying on autonomous humidity regulation.

The current firmware disables the SWJ interface in HAL MSP initialization. Verify the programming/reset method for your board before changing debug configuration.
