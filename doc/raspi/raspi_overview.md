# Raspberry Pi Overview

This document records the facts about the Raspberry Pi mounted on the RC vehicle. Wiring and networking are covered in the [related documents](#4-related-documents).

## 1. Hardware

| Item | Value |
|---|---|
| Model | Raspberry Pi 4 Model B |
| SoC / CPU | Broadcom BCM2711, quad-core Cortex-A72 (64-bit) |
| RAM | To be confirmed |
| Power input | USB-C, 5 V / 3 A |
| GPIO | 40-pin header, 3.3 V logic (not 5 V tolerant) |

### 1.1 GPIO header pinout

The table is laid out like the header seen from above, with the USB ports at the bottom. Pin 1 is at the top left, and the even-numbered pins are along the board edge. For an illustrated version, see [pinout.xyz](https://pinout.xyz/) or run `pinout` on the Pi (included with gpiozero).

| Function | Pin | Pin | Function |
|---:|:---:|:---:|:---|
| 3.3 V | 1 | 2 | 5 V |
| GPIO2 (I2C SDA) | 3 | 4 | 5 V |
| GPIO3 (I2C SCL) | 5 | 6 | GND |
| GPIO4 | 7 | 8 | GPIO14 (UART TXD) |
| GND | 9 | 10 | GPIO15 (UART RXD) |
| GPIO17 | 11 | 12 | GPIO18 (PWM0) |
| GPIO27 | 13 | 14 | GND |
| GPIO22 | 15 | 16 | GPIO23 |
| 3.3 V | 17 | 18 | GPIO24 |
| GPIO10 (SPI MOSI) | 19 | 20 | GND |
| GPIO9 (SPI MISO) | 21 | 22 | GPIO25 |
| GPIO11 (SPI SCLK) | 23 | 24 | GPIO8 (SPI CE0) |
| GND | 25 | 26 | GPIO7 (SPI CE1) |
| GPIO0 (HAT ID, reserved) | 27 | 28 | GPIO1 (HAT ID, reserved) |
| GPIO5 | 29 | 30 | GND |
| GPIO6 | 31 | 32 | GPIO12 (PWM0) |
| GPIO13 (PWM1) | 33 | 34 | GND |
| GPIO19 (PWM1) | 35 | 36 | GPIO16 |
| GPIO26 | 37 | 38 | GPIO20 |
| GND | 39 | 40 | GPIO21 |

Software uses the GPIO number, not the physical pin number: `servo_gpio_pin` = 17 means GPIO17, which is physical pin 11.

For the pins this vehicle uses, see [Signals and ground](../device_control/rc_vehicle_wiring.md#42-signals-and-ground) in the wiring document.

## 2. Host OS

| Item | Value | Command to check |
|---|---|---|
| OS | To be confirmed | `grep PRETTY_NAME /etc/os-release` |
| Kernel | To be confirmed | `uname -r` |
| Architecture | Must be `aarch64` (the container image is ARM64) | `uname -m` |
| GPIO device | `/dev/gpiochip0` | `ls -l /dev/gpiochip*` |

RAM can be checked with `free -h`.

## 3. Host setup

ROS 2 runs in a Docker container, so the host needs only:

- Docker
- A `gpio` group that has access to `/dev/gpiochip0`

[docker-run-for-raspi.sh](../../docker_script/docker-run-for-raspi.sh) passes both the device and the group to the container. To check them on the host:

```bash
docker --version
getent group gpio        # must print a line; the script reads the group ID from it
ls -l /dev/gpiochip0     # group should be gpio, with rw permission
```

PWM is generated in software by `lgpio`, so no PWM overlay is needed in `config.txt`.

See the [README](../../README.md) for how to pull the image and start the container.

## 4. Related documents

- [RC Vehicle Wiring](../device_control/rc_vehicle_wiring.md): pin assignments and power
- [PC-Raspberry Pi networking](../communication/pc_raspi_ros2_networking.md): ROS 2 communication over Zenoh
- [Dockerfile.raspi](../../.devcontainer/sub/Dockerfile.raspi): container image definition
