# ekf-hardware-validation FreeRTOS Sensor + Actuator Bring-up

FreeRTOS-based EK-TM4C123GXL starter with integrated sensor pipelines and a rudder actuator sweep task.

## Clone With Submodules (Required)

If you already cloned without submodules:
```bash
git submodule update --init --recursive
```

## Included Sensors
- `ICM-20948` (I2C): accel + gyro + internal temp + magnetometer
- `BMP384` (I2C): compensated pressure + temperature
- `TMP102` (I2C): temperature
- `SAM-M8Q` (UART1): NMEA (`RMC` + `GGA`) position/fix data

## Included Actuators
- `DS3218MG` rudder servo (PWM): slow sweep test task
- Motor init slot reserved in actuator subsystem (`motor_init` stub)

## Hardware Wiring (EK-TM4C123GXL)

### MCU pin map
- `I2C0 SCL`: `PB2`
- `I2C0 SDA`: `PB3`
- `UART1 RX`: `PB0`
- `UART1 TX`: `PB1`
- `ICM-20948 DRDY`: `PE1`
- `BMP384 DRDY`: `PE2`
- `SPI0 SCLK` (SD): `PA2`
- `SPI0 CS` (SD): `PA3`
- `SPI0 MISO` (SD): `PA4`
- `SPI0 MOSI` (SD): `PA5`
- `Rudder servo PWM`: `PB6` (`M0PWM0`)

### Sensor connections
- `ICM-20948`:
- `VDD -> 3.3V`, `GND -> GND`, `SCL -> PB2`, `SDA -> PB3`, `INT/DRDY -> PE1`
- `AD0` low for `0x68` (high for `0x69`)
- `BMP384`:
- `VDD -> 3.3V`, `GND -> GND`, `SCL -> PB2`, `SDA -> PB3`, `INT/DRDY -> PE2`
- `SDO/ADDR` low for `0x76` (high for `0x77`)
- `TMP102`:
- `VCC -> 3.3V`, `GND -> GND`, `SCL -> PB2`, `SDA -> PB3`
- `ADDR` configured for `0x48`
- `SAM-M8Q`:
- `VCC -> 3.3V`, `GND -> GND`, `TX -> PB0 (UART1 RX)`, `RX -> PB1 (UART1 TX)`
- UART: `9600` baud

### Actuator connections
- `DS3218MG` rudder servo:
- `Signal -> PB6 (M0PWM0)` from TM4C
- `Servo V+ -> external 6.0V-6.8V BEC/UBEC` (do not use MCU 3.3V/5V rail)
- `Servo GND -> power ground`, and tie that ground to TM4C `GND`
- Recommended local rail decoupling near servo connector: `470uF-1000uF` electrolytic + `0.1uF` ceramic

### Shared bus notes
- `ICM-20948`, `BMP384`, and `TMP102` share `I2C0`.
- Ensure SDA/SCL pull-ups are present (`2.2k` to `10k` to `3.3V`).
- SD card logging expects SPI wiring above and a FAT32-formatted card.

## Runtime Model
- Sensor subsystem:
- one FreeRTOS task per sensor
- one queue for normalized samples (`sensor_sample_t`)
- one logger task writing sample output to UART0
- logger task writes structured per-stream logs to FAT32 files under `logs/` when SD init succeeds
- Actuator subsystem:
- explicit `motor_init` and `servo_init` during startup
- one FreeRTOS rudder task that sweeps DS3218MG slowly between configured angles
- Static allocation only (tasks + queue).
- I2C0 transactions are blocking and mutex-protected in task context.
- Sensor readiness is interrupt-driven through GPIO DRDY lines:
- `ICM-20948` DRDY -> GPIOE ISR (`PE1`) -> semaphore.
- `BMP384` DRDY -> GPIOE ISR (`PE2`) -> semaphore.
- UART1 GNSS RX is ISR-driven (`UART1_Handler`) into a byte queue.

## Important Notes
- I2C bus sharing is mutex-protected in `platform_i2c.c`; busy-wait is only used during active bus transactions.
- Sensor-ready waiting is handled in `platform_sensor_irq.c` (no polling loop while waiting for new BMP/ICM samples).
- GNSS uses UART1 at `9600` baud.
- SD logging uses FatFs on top of SPI0 SD block I/O.
- Card must already be FAT32-formatted.
- Sensor/EKF CSV outputs are split by source:
- `logs/tmp102.csv`
- `logs/bmp384.csv`
- `logs/icm20948.csv`
- `logs/sam_m8q.csv`
- `logs/ekf.csv`
- `logs/system.log` for boot/status/errors
- ICM magnetometer support is required during initialization (AK09916 startup must succeed).
- AK09916 access uses the ICM-20948 internal I2C master path (`I2C_SLV4` for startup + `I2C_SLV0` streaming).
- ICM startup logs include the last init failure reason on retries.
- Decision log and tradeoffs are documented in `SensorIntegrationDecisions.md`.
- Build must include FatFs sources/headers (`ff.h`, `diskio.h`, `ffconf.h`).

## Task Priorities
- `icm20948` task: `tskIDLE_PRIORITY + 2`
- `tmp102` task: `tskIDLE_PRIORITY + 1`
- `bmp384` task: `tskIDLE_PRIORITY + 1`
- `sam_m8q` task: `tskIDLE_PRIORITY + 1`
- `rudder` task: `tskIDLE_PRIORITY + 1`
- `sensor_log` task: `tskIDLE_PRIORITY + 1`

## Layout
- `src/main.c`: boot + subsystem startup + scheduler start.
- `src/sensors/sensor_tasks.c`: task creation and queue flow.
- `src/actuators/actuator_tasks.c`: actuator init (`motor_init`, `servo_init`) and rudder task.
- `src/sensors/*.c`: sensor drivers.
- `src/platform/*.c`: TM4C bus drivers (`I2C`, `UART`, `SPI`, sensor IRQ GPIO).
- `src/storage/*.c`: SD card driver, FatFs `diskio` glue, and SD log pipeline.
- `inc/actuators/*.h`: actuator task interfaces.
- `inc/sensors/*.h`: public sensor/task/sample interfaces.
- `inc/storage/*.h`: SD card/log interfaces.
- `src/third_party/bmp3/*`: Bosch BMP3 compensation API.

## CCS import/build
1. In CCS: `File -> Import -> CCS Projects`
2. Select this repository root (`.../ekf-hardware-validation`)
3. Build `Debug`
4. Flash/debug with `target_config.ccxml`

## Expected UART0 Output
- Boot lines
- Sensor and actuator startup lines
- Periodic `[TMP102] ...` lines
- Periodic `[BMP384] ...` lines
- Periodic `[ICM20948] ...` lines
- Periodic `[SAM-M8Q] ...` lines
- Periodic `[RUDDER] angle=...` lines at sweep endpoints

## Host build (sanity only)
```powershell
cmake -S . -B build-hw-test
cmake --build build-hw-test
.\build-hw-test\Debug\hardware_test_hello.exe
```
