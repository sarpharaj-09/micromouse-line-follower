# ESP32 Micromouse – Final Pin Configuration

**Controller:** ESP32-WROOM-32 / ESP32 DevKit V1  
**Design:** QTR-8A line sensor, TB6612FNG motor driver, I2C OLED, MPU6050, three menu buttons, and status LEDs.

> This document records the currently selected pin assignments. GPIO12 is assigned to MPU6050 INT, but it is an ESP32 strapping pin; follow the startup warning in the hardware notes before fabricating the PCB.

## 1. QTR-8A Line Sensor

| QTR-8A pin | ESP32 GPIO | ESP32 ADC channel |
|---|---:|---|
| A0 | GPIO26 | ADC2_CH9 |
| A1 | GPIO25 | ADC2_CH8 |
| A2 | GPIO33 | ADC1_CH5 |
| A3 | GPIO32 | ADC1_CH4 |
| A4 | GPIO35 | ADC1_CH7 |
| A5 | GPIO34 | ADC1_CH6 |
| A6 | GPIO39 (VN) | ADC1_CH3 |
| A7 | GPIO36 (VP) | ADC1_CH0 |

- Power the QTR-8A from **3.3 V** so its analog outputs remain within ESP32 input limits.
- GPIO34, GPIO35, GPIO36 and GPIO39 are input-only, which is suitable for analog sensor inputs.
- GPIO25 and GPIO26 use ADC2. Bluetooth can be used with ADC2, but avoid enabling Wi-Fi while relying on these analog readings.

## 2. OLED Display – I2C

| OLED pin | ESP32 connection |
|---|---|
| SDA | GPIO21 |
| SCL | GPIO22 |
| VCC | 3.3 V (if supported by the module) |
| GND | GND |

Typical I2C address: `0x3C` (confirm the actual module address).

## 3. MPU6050 – I2C and Interrupt

| MPU6050 pin | ESP32 connection |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |
| AD0 | GND (address `0x68`) |
| INT | GPIO12 |

The OLED and MPU6050 share the same I2C bus. Their usual addresses (`0x3C` and `0x68`) are different, so they can operate together.

### GPIO12 startup warning

GPIO12 (MTDI) is an ESP32 strapping pin used to select the flash supply voltage. For the usual ESP32-WROOM-32 3.3 V flash configuration, it must be LOW when the chip samples its strapping pins during reset.

- Do **not** add a pull-up to GPIO12.
- Configure the MPU6050 interrupt only after startup; keep its INT output inactive/LOW during ESP32 reset and boot.
- Check the exact MPU6050 breakout board and its INT output behavior. Some modules may have circuitry that changes the line's reset-time level.
- Test cold power-on and reset with the MPU6050 connected, including repeated tests. If GPIO12 can be HIGH during reset or boot becomes unreliable, move INT to a suitable non-strapping GPIO before PCB fabrication.
- INT is optional. The MPU6050 can be polled over I2C if a safe interrupt pin is unavailable.

## 4. TB6612FNG Motor Driver

| TB6612FNG pin | ESP32 connection |
|---|---|
| PWMA | GPIO4 |
| AIN1 | GPIO16 |
| AIN2 | GPIO17 |
| PWMB | GPIO19 |
| BIN1 | GPIO23 |
| BIN2 | GPIO18 |
| STBY | GPIO27 |
| VCC | 3.3 V |
| VM | Appropriate motor supply |
| GND | Common GND |

- Add a **10 kΩ pull-down** from STBY to GND so the driver remains disabled while the ESP32 starts.
- Set STBY HIGH in firmware only after initialization and when motor operation is permitted.
- Confirm motor stall current and driver thermal limits before selecting the motor supply and PCB copper widths.

## 5. OLED Menu Buttons

| Button | ESP32 GPIO | Function |
|---|---:|---|
| SW1 | GPIO14 | UP / previous item |
| SW2 | GPIO15 | DOWN / next item |
| SW3 | GPIO13 | SELECT / confirm; long press = BACK |

**Wiring:** Each button connects its GPIO to GND when pressed. Use a 10 kΩ pull-up to 3.3 V or the ESP32 internal pull-up. Pressed = LOW; released = HIGH.

GPIO15 is a strapping pin. The selected circuit has reportedly passed the user's boot tests. Preserve the tested pull-up arrangement and retest the final PCB during cold boot and reset.

## 6. LEDs

| LED | ESP32 GPIO | Function |
|---|---:|---|
| External status LED | GPIO5 | Firmware-defined status indication |
| Onboard DevKit LED | GPIO2 | Built-in LED; reserved, no external button/peripheral |

**External status LED wiring:** GPIO5 → 330 Ω series resistor → LED anode; LED cathode → GND.

GPIO5 is a strapping pin. The selected LED circuit has reportedly passed the user's boot tests. Preserve the tested circuit and verify the final PCB during cold boot and reset.

## 7. UART / USB Programming

| ESP32 GPIO | Function |
|---|---|
| GPIO1 | UART0 TX |
| GPIO3 | UART0 RX |

These pins are normally used by the DevKit USB-to-serial interface for programming and serial debugging. Avoid loading them with peripherals that could interfere with flashing.

## 8. Complete GPIO Allocation

| GPIO | Assignment | Notes |
|---:|---|---|
| GPIO0 | Boot mode | Reserved for boot/program mode |
| GPIO1 | UART0 TX | USB serial |
| GPIO2 | Onboard LED | Reserved |
| GPIO3 | UART0 RX | USB serial |
| GPIO4 | TB6612 PWMA | Motor PWM |
| GPIO5 | External status LED | Strapping pin; tested circuit |
| GPIO6–GPIO11 | Internal SPI flash | Do not use |
| GPIO12 | MPU6050 INT | Strapping pin; see startup warning |
| GPIO13 | SW3 SELECT / BACK | Button to GND |
| GPIO14 | SW1 UP | Button to GND |
| GPIO15 | SW2 DOWN | Strapping pin; tested circuit |
| GPIO16 | TB6612 AIN1 | Motor direction |
| GPIO17 | TB6612 AIN2 | Motor direction |
| GPIO18 | TB6612 BIN2 | Motor direction |
| GPIO19 | TB6612 PWMB | Motor PWM |
| GPIO21 | OLED + MPU6050 SDA | Shared I2C |
| GPIO22 | OLED + MPU6050 SCL | Shared I2C |
| GPIO23 | TB6612 BIN1 | Motor direction |
| GPIO25 | QTR A1 | ADC2_CH8 |
| GPIO26 | QTR A0 | ADC2_CH9 |
| GPIO27 | TB6612 STBY | 10 kΩ pull-down |
| GPIO32 | QTR A3 | ADC1_CH4 |
| GPIO33 | QTR A2 | ADC1_CH5 |
| GPIO34 | QTR A5 | ADC1_CH6; input-only |
| GPIO35 | QTR A4 | ADC1_CH7; input-only |
| GPIO36 | QTR A7 | ADC1_CH0; input-only |
| GPIO39 | QTR A6 | ADC1_CH3; input-only |

## 9. Power and PCB Notes

- Use a regulated supply appropriate for the ESP32 DevKit input. Verify the exact board's VIN/5V pin and regulator limits.
- Supply the TB6612FNG motor rail (VM) from a motor supply within the driver's and motors' ratings. Do not power motors from the ESP32 3.3 V rail.
- Connect all grounds together, while routing motor current returns away from sensitive analog sensor ground paths.
- Check I2C pull-ups: SDA/SCL must be pulled up to **3.3 V**, not 5 V. If both breakout boards include pull-ups, verify their combined resistance is appropriate.
- Place local decoupling capacitors near modules and suitable bulk capacitance near the motor driver supply.
- Keep QTR analog traces short and away from motor/PWM traces.
- Keep the ESP32 antenna area clear according to the exact module/DevKit layout.
- Add test points for 3.3 V, 5 V, GND, STBY, I2C and (where practical) sensor outputs.

## 10. Pre-fabrication Verification

- [ ] Confirm exact ESP32 DevKit/module footprint and connector orientation.
- [ ] Test all three buttons during normal operation.
- [ ] Test GPIO5, GPIO12 and GPIO15 circuits during cold power-on and reset.
- [ ] Confirm GPIO12 is LOW throughout the ESP32 strapping-sample period with MPU6050 connected.
- [ ] Verify OLED and MPU6050 I2C addresses using an I2C scanner.
- [ ] Verify QTR analog outputs never exceed ESP32 input limits.
- [ ] Confirm motor stall current, battery voltage, TB6612 limits and PCB trace widths.
- [ ] Verify USB programming and serial debugging with the complete circuit connected.
