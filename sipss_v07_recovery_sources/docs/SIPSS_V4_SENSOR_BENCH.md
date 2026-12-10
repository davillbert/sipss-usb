# SIPSS V4 — USB sensor bench v0.4 (candidate)

Base: `92dda7109fda1aba051d3d4885e68a3e7d55ca7c`, uploaded sipss_current.zip.

## Scope

This remains an experimental firmware, not a certified flight build. Use the USB-powered board alone, with all actuator, ignition and power-stage wiring physically disconnected, until `vz_down_mps`, `tilt_deg` and `m5` have been checked. Pad M5 is PC8 and is held low until the descent or tilt estimate asserts it. Console commands `m5 on`, `m5 off` and `m5 auto` override that level. PB0 is M3 and is not driven. The LED is still not driven. UART text output is disabled.

The original BOOT, FW slot addresses and capacities, USB CDC transport, protocol v2 framing, and GDB sources are preserved. The GDB mock is still a simulation; the prebuilt GDB ELF/HEX must not be mistaken for this updated firmware. The patch contains no ready-to-flash binaries.

## Hardware assumptions

SpeedyBee F405 V4 target: ICM-42688-P on SPI1 and DPS310 on I2C1. Based on Betaflight target configuration; actual parts, power, bus behavior and calibration must be checked on the bench. I2C is not the old V3 assumption from the supplied board.c. The old LED mapping conflicted with a motor resource. The LED function is still a no-op. `gate_set` drives PC8, the SpeedyBee pad M5.

- ICM: register identity, reset, 100 Hz configuration, and read-only sample query. Conversion uses sensor-native axes, no board-frame transformation or calibration.
- DPS310: identify device, wait for calibration coefficients, select their temperature source, configure 4 Hz at oversampling 1, read fresh data and factory coefficients. Compensation of the logged raw sample still happens on the PC. The application image also runs an online vertical-channel estimate from the compensated pressure and the IMU; that estimate is what can assert PC8.
- Invalid/not-ready data is not printed as a valid zero measurement. A query can contain valid data for just one sensor. Retry after a second to allow fresh samples.

## Apply in your existing repository

1. Ensure `git status` is clean, then create `git switch -c feature/sipss-v4-sensors` (choose another name if it exists).
2. Extract this ZIP to the root of speedybee_usb_test, replacing only the files in the ZIP. Check `git diff` and `git status`.
3. In Visual Studio, open sipss_speedybee.sln and regenerate CMake if necessary. Build `sipss_full`. The root CMake file uses the existing VisualGDB/GCC toolchain from the parent directory, not a CMake preset. Alternatively, from an already configured build tree, use `cmake --build <actual-build-directory> --target sipss_full`.
4. Keep a backup of your old combined image. Use only the newly generated `sipss_speedybee_full.hex` for USB-powered sensor bench verification, and not the old file in firmware/ or GDB debug image. Check timestamps/build log; Verify programming via DFU. This overwrites boot/metadata/app images. Do not connect any power-stage equipment.
5. After reconnecting USB, close VisualGDB's debug session and GDB bridge, identify COM using `python -m serial.tools.list_ports -v`, then start `python tools/sipss_console.py --port COM7` (substitute actual COM).
6. Use `ping`, `fields`, `get imu_ok`, `get baro_ok`, `sensors`. `sensors` returns a single fresh read-only sample where available. It is not a continuous sampler; repeat after 1 s. Inspect flags before treating any measurement as valid. Expected ICM ID 0x47; DPS310 product ID lower nibble 0 (revision in upper nibble); address usually 0x76 or 0x77. For a stationary board, magnitude of acceleration should be roughly 1 g, gyro near zero after bias, pressure near ambient (weather and altitude dependent). These are expectations, not measured results.

## Wire protocol

Existing frame format unchanged. New diagnostic request `0x41`, empty request payload. On an application image the response has status 0 followed by 48 bytes: version 1, flags (bit0/1 initialized, bit2/3 fresh read succeeded for IMU/baro), ICM ID, DPS ID, DPS address, reserved, uptime LE32, 14 bytes IMU, 6 bytes DPS raw, 18 bytes calibration. `tools/sensor_decode.py` converts signed big-endian data and compensation coefficients. BOOT responds with unsupported status. Existing numeric field indexes retained; names at index 3 and 4 change to `imu_ok`, `baro_ok`. The historical names of the two board ID functions are retained solely for compatibility with the GDB mock.

## Validation performed

- Changed C units compiled as ARM Cortex-M4 object files via Clang with warnings-as-errors, including BOOT/FW1/FW2 variants of field handler.
- HAL SPI/I2C source modules compiled to ARM objects.
- Python syntax checks and two unit tests passed: signed conversion and compensated sample; missing/invalid sample handling.
- Not performed: full firmware linking, Windows ARM GCC/VisualGDB build, hardware measurement or USB validation of this revision. Existing bundled firmware files are unchanged and are old. Do not call this an operational release.

## Internal Flash journal (not implemented)

Existing FW2 covers sectors 7–11. It is unsafe to put logs into the final sectors while old BOOT can erase all of FW2. The next storage-only bench stage must first resolve all map consumers (flash_map.h, linker script, make_full.py, host size checks, boot validation and erase bounds), then test isolation of a journal from firmware updates. Proposed reservation: sectors 10–11, 256 KiB total. Do not write a journal there with the current map. The F405 is single-bank; measure erase/program stall effects on USB and data acquisition. No microSD dependency introduced.

## Sources

- https://betaflight.com/docs/wiki/boards/current/SPEEDYBEEF405V4
- https://github.com/betaflight/unified-targets/blob/master/configs/default/SPBE-SPEEDYBEEF405V4.config
- https://github.com/ArduPilot/ardupilot/blob/master/libraries/AP_HAL_ChibiOS/hwdef/speedybeef4v4/README.md
- https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/ds-000347-icm-42688-p-v1.6.pdf
- https://www.infineon.com/assets/row/public/documents/24/49/infineon-dps310-datasheet-en.pdf
