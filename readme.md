<div align="center">

# Falcon-Edge

**An open hardware flying wing, built around its own flight computer.**

A 400 g airframe, a custom ESP32 board and the firmware that ties them together.

![MCU](https://img.shields.io/badge/MCU-ESP32-e7352c?style=flat-square)
![Firmware](https://img.shields.io/badge/firmware-ESP--IDF%20%2B%20FreeRTOS-00979d?style=flat-square)
![Telemetry](https://img.shields.io/badge/telemetry-LoRa%20%2B%20Wi--Fi%20LR-6f42c1?style=flat-square)
![Hardware](https://img.shields.io/badge/hardware-KiCad%209-314cb0?style=flat-square)
![License](https://img.shields.io/badge/license-CERN--OHL--S%20v2-555?style=flat-square)
![Status](https://img.shields.io/badge/status-in%20development-d4a017?style=flat-square)

<img src="light.png" alt="Render of the Falcon-Edge light airframe" width="100%">

[Flight computer](#flight-computer) · [Firmware](#firmware) · [Airframe](#airframe) · [Getting started](#getting-started) · [Status](#status) · [Hackaday.io](https://hackaday.io/project/203901)

</div>

---

## Why

Most DIY wings start from an off-the-shelf autopilot and a foam kit. Falcon-Edge
starts from a blank schematic: the board, the control loops and the airframe are
designed together, and all the electronics and code are open.

- **One board** carries the ESP32, the inertial and pressure sensors, the LoRa radio and the power supplies.
- **Two radio links**: LoRa for range, Wi-Fi Long Range for rate.
- **Half the weight**: the light airframe comes down from 800 g to 400 g.
- **Quick to service**: hatches give access to the battery, the connectors and the board.

## Flight computer

<img src="3d.png" alt="3D render of the flight computer" width="70%">

| | |
| --- | --- |
| **MCU** | ESP32-WROOM-32, dual core, Wi-Fi and Bluetooth |
| **IMU** | MPU-6050, 6 axes |
| **Barometer** | BMP280 |
| **Radio** | RFM95W LoRa module, 868 MHz, edge SMA connector |
| **GNSS** | UART header for an external receiver |
| **Outputs** | Two elevon servos and one ESC, 50 Hz PWM |
| **USB** | CH340C bridge with automatic reset into the bootloader |
| **PCB** | 4 layers, KiCad 9 |

<details>
<summary><b>Layout and schematic</b></summary>

![PCB layout](pcb.png)

![Schematic](schematic.png)

</details>

### Companion boards

| Folder | What it is |
| --- | --- |
| [`hardware/`](hardware) | The flight computer above |
| [`hardware-v2/`](hardware-v2) | Next revision, in progress: BMI160 IMU, USB-C, switching regulators |
| [`position_hardware/`](position_hardware) | Small sensor board: MPU-9250 and BMP280 |
| [`camera-stabilization_hardware/`](camera-stabilization_hardware) | Camera stabilisation driver: ATmega328PB and ULN2003 |

## Firmware

ESP-IDF and FreeRTOS, about 2,000 lines of C, with a driver for each part.

```mermaid
flowchart LR
    S["IMU · compass · barometer<br/>100 Hz"] --> F["Attitude<br/>complementary filter"]
    F --> P["PID<br/>roll · pitch · yaw · altitude"]
    P --> M["Elevon mixer"]
    M --> O["2 servos + ESC"]
    G["GNSS<br/>10 Hz"] --> T["Telemetry"]
    F --> T
    T --> L["LoRa 1 Hz"]
    T --> W["Wi-Fi LR 5 Hz"]
    C["LoRa commands<br/>arm · disarm · setpoints"] --> P
```

- **Attitude**: gyro and accelerometer fused by a complementary filter, heading corrected by a tilt-compensated compass
- **Control**: four PID loops at 100 Hz with anti-windup and clamped outputs
- **Mixing**: roll and pitch combined on the two elevons, throttle driven by the altitude loop
- **Arming**: refused until the IMU is calibrated, outputs neutral while disarmed

More in the [firmware README](firmware/README.md), the [motor and servo guide](firmware/MOTOR_CONTROL_GUIDE.md) and the [Wi-Fi Long Range guide](firmware/WIFI_LR_GUIDE.md).

## Airframe

| Standard, 800 g | With an EchoGuard-8 antenna hatch |
| --- | --- |
| ![Standard airframe](global.png) | ![Hatch with eight GNSS antennas](plane_gps_module.png) |

The hatch on the right carries the eight antennas of
[EchoGuard-8](https://github.com/rmingon/EchoGuard-8), my GNSS fusion board that
cross-checks eight receivers and flags interference.

<details>
<summary><b>Inside the pod</b></summary>

![Top hatch](top-window.png)

![Bottom hatch](bottom-window.png)

</details>

## Getting started

**Board**: open `hardware/hardware.kicad_pro` in KiCad 9 or later, then export the
Gerbers and the BOM for your manufacturer.

**Firmware**: plug in the board over USB, then:

```bash
git clone https://github.com/rmingon/Falcon-Edge.git
cd Falcon-Edge/firmware
pio run -t upload
pio device monitor
```

Pins, PID gains and radio settings are in [`firmware/include/config.h`](firmware/include/config.h).
The firmware expects an HMC5883L compass on the I²C bus.

> [!WARNING]
> Remove the propeller for every bench test, and set the LoRa frequency allowed in
> your region before transmitting.

## Status

| | |
| --- | --- |
| Flight computer | designed and routed |
| Firmware | sensors, attitude, control loops, mixer and telemetry written |
| Flight tests and PID tuning | to do |
| Hardware v2 | schematic in progress |
| Airframe CAD files | to be published |

**Next**: loss-of-signal failsafe, battery monitoring, on-board logging, return to home and waypoints.

## Contributing

Issues and pull requests are welcome. For a hardware change, attach a screenshot
of the board; for a mechanical one, a photo or a render.

## License

| Part | License |
| --- | --- |
| Hardware and CAD | [CERN-OHL-S v2](LICENSE-hardware) |
| Firmware | [Apache 2.0](LICENSE-code) |
| Documentation and images | [CC BY 4.0](LICENSE-docs) |

If you reuse this project, please credit it as described in [NOTICE](NOTICE):

> Based on Falcon-Edge by Ronan Mingon (https://github.com/rmingon/Falcon-Edge)

Designed by [Ronan Mingon](https://github.com/rmingon).
