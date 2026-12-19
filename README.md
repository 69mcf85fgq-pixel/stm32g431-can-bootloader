# STM32G431 CAN bootloader

[![Host checks](https://github.com/69mcf85fgq-pixel/stm32g431-can-bootloader/actions/workflows/ci.yml/badge.svg)](https://github.com/69mcf85fgq-pixel/stm32g431-can-bootloader/actions/workflows/ci.yml)

Update the inactive application on a single-bank STM32G431CBU6 and recover if a trial image fails. A Linux maintenance client distinguishes a lost CAN reply from a failed installation. It queries the running slot before deciding what happened.

[Boot policy](boot/policy.c) · [Flash map](boot/layout.h) · [Maintenance UI](host/maintenance.cpp) · [Failure cases](docs/recovery.md)

```mermaid
stateDiagram-v2
    [*] --> Stable
    Stable --> Staging: receive numbered blocks in RAM
    Staging --> Stable: invalid package or abort
    Staging --> Trial: verify and install inactive image
    Trial --> Confirmed: successful checks and confirmation
    Trial --> Reverted: watchdog reset before confirmation
    Confirmed --> Stable: select new slot
    Reverted --> Stable: select previous slot
```

## Run without hardware

On Ubuntu with GCC, G++ (C++17), Python 3, Bash, pkg-config, libusb and Qt 5:

```bash
git clone https://github.com/69mcf85fgq-pixel/stm32g431-can-bootloader.git k8c-g431-can
cd k8c-g431-can
sudo apt-get install build-essential pkg-config libusb-1.0-0 qtbase5-dev python3
bash boot/test.sh
bash host/build.sh
bash host/build-maintenance.sh
```

The first script runs a boot decision simulator. The second builds and tests the transport, staging and sensor logic. Image-dependent tests run only when locally built A/B binaries are present. The last command builds the Qt maintenance console without opening a device.

## Flash budget

| Region | Start | Size |
| --- | --- | ---: |
| Loader | `0x08000000` | 16 KiB |
| Application A | `0x08004000` | 54 KiB |
| Application B | `0x08011800` | 54 KiB |
| Metadata pages | `0x0801F000` and `0x0801F800` | 2 × 2 KiB |

Each application is linked to its own base address. The **16 KiB RAM staging limit** is smaller than either flash slot. The transfer protocol cannot install a 54 KiB payload unchanged.

## Build the target images

Use Windows PowerShell with STM32CubeG4 v1.6.2, Python 3 on PATH and an Arm GNU toolchain. The default Cube location is under the user's STM32Cube repository. Supply `-Cube` for a different installation.

```powershell
.\boot\build.ps1 -Gnu "D:\Toolchains\ArmGNU\bin"
```

[The builder](boot/build.ps1) compiles the loader and slot-specific applications. [The packer](boot/pack.py) checks the images and emits local artifacts in `build/ab`. Building does not flash a device. Generated firmware, programmer dumps, the Cube SDK and kernel binaries are excluded.

## On the bench

- **Target.** FreeRTOS on STM32G431, FDCAN in Classical CAN mode at 500 kbit/s, standard identifiers and eight-byte frames. The firmware also supports an MPU6050 for a [camera stabilization experiment](https://github.com/69mcf85fgq-pixel/rk3588-visual-imu-stabilization).
- **Host.** ARM64 Linux on KICKPI K8C with an XCAN-USB adapter. [SocketCAN](host/socketcan_link.hpp) and [direct USB](host/usb_link.hpp) are alternative transports. Only one may own an interface. Use a compatible kernel driver from your distribution. The reference bench helper rejects an unknown kernel/module combination.
- **UI.** `bash run.sh maintenance` starts the desktop client. Its operator prompts are in Chinese. Use a dedicated test board, verify the flash geometry, have a working SWD recovery path and check the active slot before any write.

## What was measured?

A hardware upgrade from A v1.6 to B v1.7 transferred 13,040 bytes in 3,260 data blocks with no block retries. RAM staging took 11.115 s. That interval excludes installation, reboot and confirmation. [Recovery notes](docs/recovery.md) separate hardware checks from simulated failures.

**Scope:** this is a bench updater. CRC detects data corruption. It does not establish firmware authenticity. Do not use it as a secure boot chain.

## Related projects

- [RK3588 event recorder](https://github.com/69mcf85fgq-pixel/rk3588-event-camera)
- [Camera and IMU stabilization](https://github.com/69mcf85fgq-pixel/rk3588-visual-imu-stabilization)
