# GyroCube - Self-Balancing Cube

![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Firmware](https://img.shields.io/badge/Firmware-1.15-blue)
![Arduino ESP32](https://img.shields.io/badge/Arduino--ESP32-2.0.17-orange)
![Android](https://img.shields.io/badge/Android-1.03-green)
![Languages](https://img.shields.io/badge/Languages-EN%20%2F%20FR-blue)

## Overview

GyroCube is a self-balancing cube project with publicly available source code, based on the original model by [remrc](https://www.thingiverse.com/thing:6695891).

The cube uses three motorized reaction wheels and a motion sensor to actively maintain its balance on one corner or one of its three edges. The main objectives are stability, battery life, ease of assembly and ease of use.

## Table of contents

- [Main features](#main-features)
- [Hardware and PCB](#hardware-and-pcb)
- [3D printing](#3d-printing)
- [Firmware installation](#firmware-installation)
- [Bluetooth application](#bluetooth-application)
- [Calibration](#calibration)
- [PID settings](#pid-settings)
- [Automatic rotation](#automatic-rotation)
- [LED lighting](#led-lighting)
- [Battery monitoring](#battery-monitoring)
- [Safety instructions](#safety-instructions)
- [Videos and resources](#videos-and-resources)
- [License](#license)
- [Credits](#credits)

---

## Main features

- Automatic balancing on one corner (Vertex mode) and all three edges (Edge mode).
- Automatic detection of the balancing position and selection of the corresponding motor in Edge mode.
- Optional automatic rotation in Vertex mode, with independent control.
- Improved stability and resistance to external disturbances.
- Motor management optimized for battery life.
- Redesigned reaction wheels without counterweight screws.
- Integrated calibration and motor and encoder testing functions.
- Bluetooth application for calibration and experimental tuning.
- English and French language support.
- Storage of calibration settings, PID coefficients and LED color.
- Improved low battery warning system.
- Custom PCB, power switch and customizable LED lighting.

## Hardware and PCB

| Component | Description |
| :--- | :--- |
| Microcontroller | ESP32 DevKit with Bluetooth Classic |
| Motion sensor | MPU6050 |
| Motors | 3 × Nidec 24H with encoders and brakes |
| Reaction wheels | 3D printed |
| Battery used | 3S LiPo, 650 mAh |
| Lighting | 12 WS2812B LEDs |
| Audible warning | Buzzer |
| Controls | Power switch and LED button |

Two PCB versions are available: standard and surface-mount (SMD). The folders contain KiCad projects, manufacturing files and bills of materials (BOM).

| Resource | Standard version | SMD version |
| :--- | :--- | :--- |
| Complete folder | [Standard](PCB%26Schemas/PCB_Std/) | [SMD](PCB%26Schemas/PCB_Smd/) |
| Schematic | [PDF](PCB%26Schemas/PCB_Std/Schematic_Std.pdf) | [PDF](PCB%26Schemas/PCB_Smd/Scematic_Smd.pdf) |
| Bill of materials | [BOM](PCB%26Schemas/PCB_Std/BOM_Std.xls) | [BOM](PCB%26Schemas/PCB_Smd/BOM_Smd.xls) |
| Manufacturing files | [ZIP](PCB%26Schemas/PCB_Std/Pcb_Cube_Std.zip) | [ZIP](PCB%26Schemas/PCB_Smd/Pcb_Cube_Smd.zip) |

[Wiring diagram](PCB%26Schemas/Wiring%20diagram.PNG) · [ESP32 pinout](PCB%26Schemas/esp32-Board-with-30-pins-Pinout.png) · [PCBWay project](https://www.pcbway.com/project/shareproject/GyroCube_v1_1_5d583cf0.html)

## 3D printing

[Access the 3D printing files](3D_files/)

| Parts | Infill |
| :--- | :---: |
| Reaction wheels | 100% |
| All other parts | 20% |

> [!IMPORTANT]
> The redesigned reaction wheels must be printed with 100% infill. All other parts can be printed with 20% infill.

The new reaction wheels replace the previous design and no longer require counterweight screws. Print all three wheels using the same material and printing settings. Check their balance, mounting and free rotation before use.

Face files are available for both 12 mm and 16 mm switches.

## Firmware installation

### Requirements

- [Arduino IDE](https://www.arduino.cc/en/software).
- **esp32 by Espressif Systems** board package, version **2.0.17**.
- Required Arduino libraries, including FastLED, provided in the repository.

The `Arduino.h`, `Wire.h`, `EEPROM.h` and `BluetoothSerial.h` libraries are included with the Arduino-ESP32 environment.

> [!CAUTION]
> Use Arduino-ESP32 core version 2.0.17. Versions 3.x are not compatible with the current firmware. Use an ESP32 that supports Bluetooth Classic.

### Installing the Arduino libraries

The required libraries are provided in the [Arduino](Arduino/) folder of this repository to ensure compatibility with the firmware.

Copy the supplied library folders into the following directory on Windows:

```text
C:\Users\<Username>\Documents\Arduino\libraries\
```

Replace `<Username>` with your Windows username. If you use a custom Arduino sketchbook location, copy the libraries into its `libraries` directory instead.

There is no need to download the libraries separately through the Arduino IDE Library Manager. Restart Arduino IDE after copying them.

### Installation procedure

1. Install Arduino IDE and ESP32 core version 2.0.17 using the Boards Manager.
2. Install the supplied libraries as described above.
3. Download the [firmware folder](esp32_cube_v1.1x/), keeping all three files together.
4. Open `esp32_cube_v1.1x.ino` in Arduino IDE.
5. Select the appropriate ESP32 board and serial port.
6. Compile and upload the firmware.
7. If required, open the Serial Monitor at **115200 baud**.

### Configuration

User settings are located at the beginning of [ESP32.h](esp32_cube_v1.1x/ESP32.h).

| Parameter | Default value | Function |
| :--- | :---: | :--- |
| `SERIAL_FRENCH` | `false` | `true`: French; `false`: English |
| `START_ANIM_LEDS` | `true` | Startup LED animation |
| `VERTEX_AUTO_SPIN` | `true` | Automatic rotation in Vertex mode |

The file also contains LED brightness (`LED_LUX`), stabilization and automatic rotation settings. PID coefficients previously saved in the ESP32 memory are reloaded at startup and override the initial firmware values.

## Bluetooth application

The dedicated Android application allows users to configure the GyroCube directly from a smartphone. In particular, PID coefficients can be adjusted experimentally without connecting the cube to a computer or uploading the firmware again.

### Application features

- Bluetooth connection.
- Individual motor and encoder testing.
- Cube calibration.
- Stabilization parameter adjustments.
- Saving and reloading PID coefficients.
- English and French interface.

The language is selected using `SERIAL_FRENCH` in `ESP32.h`. The application automatically adapts its interface language to the language configured in the GyroCube firmware.

The Bluetooth device appears as **ESP32-Cube**.

- [Download the Android application (APK)](Appli%20APK/Cube_1_03.apk)
- [MIT App Inventor source project (AIA)](Appli%20APK/Cube_1_03.aia)
- [Application folder](Appli%20APK/)

## Calibration

### Initialization

Each time the cube is powered on, the firmware measures the gyroscope offsets. Do not move the cube during this phase. The LEDs light up in groups and audible signals indicate progress. Two beeps followed by two green flashes indicate that initialization is complete.

On first use, if no valid calibration is stored, the LEDs flash red after initialization. This indicates that calibration is required.

Calibration can be performed using either the Bluetooth application or the Arduino IDE Serial Monitor at 115200 baud.

### Motor and encoder testing

Before the first calibration, it is recommended to check all three motors and their encoders. The firmware tests each motor in both directions, then checks its encoder.

> [!WARNING]
> Secure the cube before starting the tests. The wheels must be able to rotate freely without coming into contact with fingers or objects.

### Serial Monitor commands

| Command | Function |
| :---: | :--- |
| `m1` | Start the motor and encoder test sequence |
| `m0` | Stop testing and return to normal operation |
| `c+` | Start calibration |
| `c-` | Confirm the calibration position |

### Calibration procedure

1. Wait until initialization and, if applicable, motor testing are complete.
2. Send `c+` or start calibration from the application.
3. Hold the cube still in the Vertex position, on its corner, and confirm with `c-`.
4. Place the cube on the reference edge (Edge A, corresponding to motor 3, indicated by the illuminated LED group).
5. Hold the cube still and confirm again with `c-`.
6. Wait for confirmation that calibration is complete.

If the position is incorrect, the firmware emits two beeps and asks you to correct the angles before confirming again.

Only one edge needs to be calibrated (the motor 3 axis, illuminated by the RGB LEDs during Edge calibration): the reference positions of the other two edges are calculated automatically. The calibration settings are saved in the ESP32's non-volatile memory.

## PID settings

The coefficients supplied with the firmware are the starting settings for the GyroCube. They can be adjusted experimentally using the Bluetooth application.

| Mode | Initial coefficients |
| :--- | :--- |
| Vertex | K1 = 180; K2 = 22; K3 = 2.60; K4 = 0.004 |
| Z axis (without automatic rotation) | zK2 = 8; zK3 = 0.30 |
| Edge | eK1 = 190; eK2 = 28; eK3 = 2.40; eK4 = 0.014 |

Changes can be saved or discarded by reloading the previously saved values. Unsaved settings are not retained after restarting the cube.

- [PID Settings Guide (English)](GyroCube_PID_Settings_Guide.pdf)
- [PID Settings Guide (French)](GyroCube_Notice_reglages_PID.pdf)

## Automatic rotation

Automatic rotation is an optional feature available when the cube is balancing on its corner (Vertex mode).

It starts gradually after five seconds of stability. Its control is independent of the usual Z-axis coefficients. If the cube becomes unstable, automatic rotation is suspended and normal Z-axis control resumes. The cube will automatically change direction to prevent the motors from building up speed.

Stability and battery life take priority over rotation, which is purely aesthetic.

### Enabling and disabling automatic rotation

The default state is defined by `VERTEX_AUTO_SPIN` in `ESP32.h`. It can be reversed for the current session by holding down the LED button while powering on the cube, until the confirmation beep is heard.

| Configuration | Normal startup | Startup with LED button held down |
| :---: | :---: | :---: |
| `true` | Enabled | Disabled |
| `false` | Disabled | Enabled |

This operation does not modify the firmware or its default setting. The selected state remains active until the cube is powered off.

## LED lighting

The GyroCube has 12 WS2812B LEDs arranged in three groups of four. The LED button allows users to customize the lighting when the cube is calibrated and not in a balancing position.

| Action | Function |
| :--- | :--- |
| Short press | Turn the LEDs on or off |
| Long press | Enter color selection mode |
| Short press in color selection mode | Select the next color |
| Long press in color selection mode | Save the color and exit selection mode |

The selected color is saved in the ESP32 memory. The startup animation can be disabled in `ESP32.h`.

## Battery monitoring

Battery voltage is monitored approximately once per second. For the 3S LiPo battery, an audible and visual warning is triggered when the measured voltage is at or below 10.2 V and above 7 V.

The lower limit allows USB testing without triggering the warning when no battery is connected. It is not an acceptable battery discharge threshold.

> [!WARNING]
> The warning does not automatically disconnect the power supply. Stop using the cube as soon as the warning is triggered to avoid excessive discharge. Monitoring the total battery voltage does not replace individual cell monitoring or protection.

## Safety instructions

- Never touch the reaction wheels while they are spinning.
- Always secure the cube during motor testing.
- Check all mechanical components before use.
- Do not use damaged or unbalanced reaction wheels.
- Keep fingers and objects away from moving parts.
- Use a suitable LiPo battery charger.
- Stop using the cube as soon as the low battery warning is triggered to avoid damaging the battery.

## Videos and resources

| Resource | Link |
| :--- | :--- |
| Explanatory video | [YouTube](https://youtu.be/zuOgj580Nhk) |
| LED function video | [YouTube](https://youtu.be/vczHyelNjr4) |
| Original 3D model | [Thingiverse](https://www.thingiverse.com/thing:6695891) |
| PCB project | [PCBWay](https://www.pcbway.com/project/shareproject/GyroCube_v1_1_5d583cf0.html) |
| Android application | [Folder](Appli%20APK/) |
| ESP32 firmware | [Source code](esp32_cube_v1.1x/) |
| Arduino libraries | [Folder](Arduino/) |
| 3D printing files | [Folder](3D_files/) |

## License

**CC BY-NC-SA 4.0**

## Credits

- **remrc**: original self-balancing cube design.
- **dinomight**: modified face files for 12 mm and 16 mm switches.
- **Pedro-51**: GyroCube development, firmware improvements, Bluetooth application, PCB and mechanical modifications.

---

GyroCube is an ongoing project focused on stability, battery life and accessibility.
