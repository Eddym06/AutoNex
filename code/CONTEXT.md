# AutoNex `code/` — AI Agent Context & Navigation Manual

> **Audience**: LLM/AI coding agents. Dense, canonical reference for `code/`.
> **Rule**: Never guess hardware pins, protocol magic bytes, coordinate frames, or WASM ABI signatures—verify against the exact files listed below.

---

## 1. Repository Topology (`code/`)

| Subsystem | Directory | Target / Runtime | Build / Test Entry |
|---|---|---|---|
| **P4 Firmware & Mission** | `code/LIDAR System/p4_firmware/` | ESP32-P4 (`esp32p4`, ESP-IDF 5.5) | `.\idf55.ps1 "code\LIDAR System\p4_firmware" build` |
| **Core Navigation C99** | `code/LIDAR System/main/`, `code/LIDAR System/orchestrator/` | P4 + WASM (pure C99, no dynamic alloc in hot path) | Compiled into `p4_firmware` & `wro_core.wasm` |
| **S3 Robot App (WiFi/Web/Cam)** | `code/S3 Robot/` | ESP32-S3 (`esp32s3`, ESP-IDF 5.5) | `$env:IDF_TOOLS_PATH="$env:USERPROFILE\.espressif"; .\idf55.ps1 "code\S3 Robot" build` |
| **Vision Core** | `code/Vision System/main/` | Shared by `S3 Robot` & standalone `Vision System` | Compiled into `S3 Robot` & `Vision System/tests/` |
| **Motor Control & Encoder** | `code/Motor Control/MIC/`, `code/Motor Control/Encoder/` | Pure C99 (`mic.c`, `encoder_core.c`) | Linked into `p4_firmware` & `wro_core.wasm` |
| **Shared Protocols & Config** | `code/shared/` | P4 + S3 + WASM | `link_protocol.*`, `sensor_table_protocol.*`, `config_fields.*`, `axle_encoder.h` |
| **WASM Simulator & Tests** | `code/simulator/` | Node.js / Browser / WASI-SDK | `python code/simulator/build_simulator.py`, `node code/simulator/tests/<test>.js` |

---

## 2. Coordinate Frames & Units (CRITICAL INVARIANTS)

Breaking sign conventions causes silent, catastrophic mission bugs (e.g., inverted turns or 120s corner stalls):
- **Field / Arena Frame** (`arena_localizer.h`, `it_plan.h`): Origin `(0, 0)` at track center; `+X` = East, `+Z` = North, `theta_deg` = **clockwise-positive from North** in `(-180, 180]`.
- **Robot Pose Reference**: Always the **rear drive axle** (NOT chassis center or LiDAR).
- **LiDAR Angles** (`hw_lidar.c`, `local_obstacle_map.h`): `0°` = robot front, **positive = right (clockwise)**, wrapped to `(-180, 180]`. Distance in `cm` (`hw_lidar.c` converts `mm / 10.0f`).
- **IMU Gyroscope** (`hw_imu.c`, `imu_yaw.h`): `dps` is **clockwise-positive**. `CONFIG_WRO_IMU_SIGN=1`: the IMU is mounted upside down (Z reads -1 g); checked on 8 Dec with a 90° right turn (+95.6°). NVS `"imu_cal"` overrides it if present. Prueba-1 re-measures the gyro bias while the car is still (motor idle, encoder fixed; `shared/gyro_zero.h`): drift at rest went from about 10°/min to 0.8°/min (90 s test). The estimator ignores zero-mean vibration (it compares quarter-window means), runs at boot until two 1 s windows agree, and the chip DLPF is ~21 Hz.
- **Steering** (`hw_steering.c`, `scs_protocol.c`): Positive angle = right turn (clockwise in forward motion).
- **Parking Frame** (`park_planner.h`, `park_ackermann.c`): `u` along outer wall in driving direction (origin at bay center), `w` from wall into lane (`0` = wall), `theta_deg` **CCW-positive from `+u`**.

---

## 3. Hardware Pinout & Bus Contracts (Current Reality)

### ESP32-P4 (`code/LIDAR System/p4_firmware/main/Kconfig.projbuild` & `sdkconfig`)
| Peripheral | GPIOs / Port | Config / Notes |
|---|---|---|
| **Motor DRV8871** | `IN1=32`, `IN2=33`, `EN=-1` | `LEDC` 5 kHz PWM (`hw_motors.c`), single Ackermann channel (`ch < 2`). Safe-boot pulldown at startup. |
| **Axle Encoder** | `B=23` (`A=-1`) | Single channel, `PCNT` counts both edges (`hw_encoders.c`); direction comes from the motor command. `1964` counts/m measured (`COUNTS_PER_REV=412`, x4 equivalent), bevel `18:35` (`1.944:1`), wheel `65 mm`. `WRO_AXLE_ENCODER_CALIBRATED=y`: the controller uses it for odometry. |
| **Servo SCS0009** | `TX=20`, `RX=21` (`UART_NUM_3`) | `1000000` baud, `ID=1`, half-duplex via Waveshare Adapter (A). Official calibration (`p4_firmware/main/steering_cal.h`): `LEFT=330` (32°), `CENTER=384`, `RIGHT=432` (34°). Bench 9 Dec: the servo stops 3–7 counts short (reads ~−29.5° / +28.5°); the planner limits itself to 32°. |
| **LiDAR D500/LD19** | `RX=22` (`UART_NUM_1`) | `230400` baud. `hw_lidar.c` auto-parses **both** WitMotion D6 (`0xAA 0x55`) and LD19/D500 (`0x54 0x2C`, 47B, CRC8). |
| **IMU** | `SDA=46`, `SCL=47` (`I2C_NUM_0`) | MPU-6050-compatible (`WHO_AM_I=0x75`) at `0x68`, `CONFIG_WRO_IMU_SIGN=1`. |
| **ToF VL53L0X/L1X** | `SDA=5`, `SCL=6` (own I²C bus) | `0x29`. `hw_tof_take()` feeds `wro_controller_tof()`: only readings the LiDAR does not explain and that approach like a fixed object become obstacles (`tof_*` config). |
| **Camera link (S3 → P4)** | `UART2 RX=4`, `TX=53` (unverified) | `921600` 8N1, `sdkconfig.camuart` (I²C and USB camera modes off). Tables decoded by `p4_runtime` (`hal.read_camera = hw_camera_read`). |
| **START Button** | `GPIO 48` | Active-low with internal pull-up. `CONFIG_WRO_WEB_START_ENABLED` is disabled for competition rules. |
| **Mission mode** | `CONFIG_WRO_MISSION_MODE` (default `0` = AUTONOMOUS) | `O <0..4>` over USB changes it and stores it in NVS (`wro/mode`). 1 open, 2 obstacles, 3 obstacles+park, 4 lot→lot. |
| **Power** | `12.3 V` boost (`CONFIG_WRO_BATT_MV=12300`) | `7 V 5200 mAh` battery -> `5 V` buck (MCUs/sensors) + `12.3 V` boost (DRV8871). |
| **Reserved / Free** | Do NOT use `24, 25` (USB-JTAG), `0, 34-36` (boot) | Free: `2, 3, 26, 37, 38`. |
| **Chassis** | 28.5 × 13 cm, wheelbase 16.3 cm | Battery moved to the rear (+2.5 cm): rear overhang 6.3 cm from the drive axle, nose 22.2 cm. LiDAR 0.6 cm behind the axle (`LIDAR_TO_REAR_CM=5.5` in `app_main.c`). |

### ESP32-S3-CAM (`code/S3 Robot/` & `code/Vision System/`)
- **Camera DVP** (`camera_pins.h`): `XCLK=15, SIOD=4, SIOC=5 (SCCB uses I2C_NUM_1), D0..D7=11,9,8,10,12,18,17,16, VSYNC=6, HREF=7, PCLK=13`.
- **OV3660 71 fps**: `CONFIG_WRO_CAM_LINE_TOTAL=1500` (`0x380C/0x380D` in `camera_source.c`) + `tools/patch_ov3660_pll.py` run automatically by `idf55.ps1`.
- **Auto-lock exposure**: `CONFIG_WRO_LOCK_AUTO_AFTER_FRAMES=90` freezes AEC/AGC/AWB after ~1.3s.
- **P4 Link (`I2C_NUM_0` Slave)**: `SDA=21, SCL=47, addr=0x42`, `CONFIG_I2C_ENABLE_SLAVE_DRIVER_VERSION_2=y`. Uses `on_request` callback returning 64-byte `[len, payload...]` blocks (`len=0` when idle to prevent SCL clock-stretching timeouts). Console logs go to `UART0`.

---

## 4. Module-by-Module Map & Dataflow

### A. P4 Hardware Abstraction (`code/LIDAR System/p4_firmware/main/`)
- `app_main.c`: Main 1 ms cooperative loop (`vTaskDelay(1)` at `CONFIG_FREERTOS_HZ=1000`). Initializes HAL, spawns `link_tx_task` and `it_worker_task` (core 1, 16 KB stack for IT & Ackermann A* planning).
  - **Warning**: `reset_runtime()` explicitly sets `cfg.pivot_enabled = false`, `cfg.sidestep_enabled = false`, `cfg.peek_enabled = false`, and currently `cfg.parking_enabled = false`.
- `hw_imu.c` / `hw_imu.h`: Samples MPU-6050 at 400 Hz (`SAMPLE_PERIOD_US=2500`). Owns `hw_imu_i2c_bus()` (`I2C_NUM_0`).
- `hw_camera.c`: P4-side transport (`I2C_NUM_0` shared master polling every 10 ms, or UART2, or USB CDC-ACM). Feeds `s_ring`.
- `hw_link.c`: Wraps `hw_camera_read/write` with `link_protocol` (`0xA6 0x5B`) while passing `sensor_table_protocol` (`0xA5 0x5A`) through to `p4_runtime`.
- `hw_motors.c`: Single-channel DRV8871 driver (`PWM_FREQ_HZ=5000`, `10-bit` LEDC). Open-loop uses `v / CONFIG_WRO_MOTOR_MAX_CM_S` (`135`); closed-loop (`CONFIG_WRO_USE_MIC`) runs 1 kHz `esp_timer` calling `mic_update()`.
  - **Bug risk**: `hw_motors_drive()` locks out if `!CONFIG_WRO_MOTORS_ENABLED || !hw_steering_ready()`. `mic_apply()` currently sets both inputs to `0.0f` on `brake_short` (coast on DRV8871, not `1/1` hard brake).
- `hw_steering.c` & `scs_protocol.c`: UART3 SCSCL driver. If uncalibrated (`< 0`), disables torque and logs `SCS CAL: pos=...` every 500 ms while keeping `ready = false`.
- `hw_encoders.c`: PCNT quadrature on `27/23`, calls `axle_encoder_degrees()`. Only feeds `wro_controller` if `CONFIG_WRO_AXLE_ENCODER_CALIBRATED` is set.
- `hw_mapstore.c`: Dual-slot (`64 KB` each) flash persistence for `trace_map` in PSRAM buffer (`EXT_RAM_BSS_ATTR`), saved **only after mission end** (`partitions.csv` `tracemap` partition) because flash erase stalls CPU.

### B. Navigation, Mapping & Control (`code/LIDAR System/main/` & `orchestrator/`)
- `p4_runtime.c`: Bridges HAL (`poll_scan`, `poll_gyro`, `read_camera`, `drive`) to `wro_controller_step()`. Runs 300 ms sensor watchdog.
- `wro_controller.c` / `.h`: Top-level state machine (`WRO_PHASE_IDLE`, `RUN`, `UTURN`, `FINISH`, `PARK_SEARCH`, `PARKING`, `DONE`, `FAULT`, `PARK_EXIT`).
  - Contains `FIELDS[]` (`~170+` parameters via `CF_FIELD`) and `wro_controller_config_set/format/parse_text()`.
  - **Hot-path warning**: Runs inside 1 ms loop; heavy work (`it_plan_step`, `park_ackermann_plan`) must run in `it_worker_task` (`*_external_worker = true`) on P4.
- `local_obstacle_map.c` / `.h`: `160×160` grid @ `2.5 cm` (`4×4 m`), Bresenham raycast, up to `12` camera objects, 343-path 3-arc lattice (`3 × 20 cm`), 3-layer hysteresis.
  - **Note**: `LOCAL_WHEELBASE_CM` in `local_obstacle_map.h` and `it_plan.c` both use the measured `16.3f`.
- `arena_localizer.c` / `park_localize.c`: Gauss-Newton + Huber point-to-wall fitting against 8 arena walls (rejects jumps `> 30 cm` or `> 8°`).
- `odometry.c`: Wheel angle + gyro yaw fusion, slip detection, resets on `> 0.5 s` gap, rejects `> 300 cm/s`.
- `it_plan.c`: Minimum-lap-time trajectory optimizer + 50 Hz pure-pursuit/curvature-FF tracker. Uses `256` stations, sliced into `it_step_evals` chunks.
- `park_ackermann.c`: A* on `121×71×36` grid (`1 cm`, `10°`) in PSRAM (`BIG_DATA`). `PARK_PLAN_VARIANTS = 1` (5 variants took 5–11s on P4).
- `trace_map.c` / `trace_parking.c`: Persistent global occupancy grid + pillar/bay map.

### C. Vision & S3 Web (`code/Vision System/main/` & `code/S3 Robot/main/`)
- `vision.c` / `.h`: HSV color segmentation (`red`, `green`, `magenta`, `blue`, `orange`) + `FIELDS[]` (`~45` parameters via `VF(...)`).
- `vision_config_cmd.c` / `vision_config_rx.c`: Already parse `clave valor` text commands for `vision_config_t` (used by `Vision System` and simulator).
- `vision_table.c` / `shared/sensor_table_protocol.c`: Encodes up to 12 detected objects (`0xA5 0x5A` framing).
- `S3 Robot/main/app_main.c`: Runs `cam_task` (core 1: capture -> `flip_rgb565` -> `vision_process_cfg` -> JPEG @ 4 Hz -> `link_write` via I²C), `lidar_task`, `link_rx_task`, `link_cmd_task`, WiFi STA, and `web_start()`.
- `S3 Robot/main/web.c` & `page.html`: On-robot WiFi telemetry/calibration UI (`/`, `/api/state`, `/cam.jpg`, `/api/start`, `/api/stop`, `/api/cal/*`, `/api/motor/*`, `/ota`). Read-only for parameters right now.
- `LIDAR System/p4_firmware/banco_p4.html` & `main/bench_web.c`: USB-Serial (`WebSerial`, `navigator.serial`) bench UI for P4 motor/encoder/IMU/LiDAR telemetry (`$T {...}` JSON at 10 Hz, `M <pct>` / `S` commands).

### D. Shared & Motor Control (`code/shared/`, `code/Motor Control/`)
- `shared/link_protocol.h/.c`: Binary framing `0xA6 0x5B` (`LINK_CMD` S3→P4, `LINK_STATE` P4→S3 with up to 512 LiDAR points + 12 cam objects).
  - **Bug risk**: Changing `link_cmd_t` or `link_state_t` requires updating both P4 (`hw_link.c`) and S3 (`S3 Robot/main/app_main.c`) and keeping `LINK_MAX_FRAME` within buffer limits.
- `shared/config_fields.c/.h`: Generic key-value text parser/formatter (`CF_FIELD`).
- `Motor Control/MIC/mic.c`: 3rd-order observer + back-EMF/friction look-ahead braking controller.

### E. Simulator (`code/simulator/`)
- **Build & Serve**: `python code/simulator/build_simulator.py` bundles `code/simulator/web/` into `code/simulator/build/simulador.html` (served at `http://localhost:8765/simulador.html`).
- `web/index.template.html` & `web/app.js`: Main UI (`WRO Simulador`). Already exposes `redSide`, `greenSide`, `judgeFollows`, `itEnable`, `withLot`, `startInLot`, `rSpeed`, plus raw textareas `ctrlText` (`wro_controller_config_t` dump) and `visionText` (`vision_config_t` dump).
- `web/core.js`, `sim.js`, `robot.js`, `field.js`, `judge.js`, `sensors.js`: JS simulation loop (`dt=0.01s`, `MOTOR_RPM=800`, `steerRateDegS=420`, `steerTauS=0.045`, `speedTauS=0.16`).
- `wasm/core_api.c`: C-to-WASM bridge exporting `wro_controller`, `it_plan`, `mic`, `vision` (`core_ctrl_config_dump`, `core_vision_config_dump`, etc.) to JS.
  - **Bug risk**: Any signature change in `LIDAR System/main/`, `orchestrator/`, `Vision System/main/`, or `shared/` requires rebuilding `wro_core.wasm` (`code/simulator/wasm/build.ps1`) and checking `test_contrato.js`.

---

## 5. Build, Flash & Test Quick Reference

- **P4 Build & Flash**: `.\idf55.ps1 "code\LIDAR System\p4_firmware" -p COM7 flash`
- **S3 Build**: `$env:IDF_TOOLS_PATH = "$env:USERPROFILE\.espressif"; .\idf55.ps1 "code\S3 Robot" build`
- **S3 Flash**: Use `esptool.py --chip esp32s3 -p COM14 ...` (note: `idf55.ps1 -p COM14 flash` may pick cached port if not careful).
- **S3 Toolchain Note**: `code/S3 Robot/sdkconfig` must keep `CONFIG_COMPILER_OPTIMIZATION_PERF=y` (`-O2`); `-Og` triggers a GCC 14.2.0 ICE segfault in IDF's `esp_lcd_panel_rgb.c`.
- **Simulator Tests**: `node code/simulator/tests/test_contrato.js`, `node code/simulator/tests/test_it_mission.js`, `code/Vision System/tools/simulate.ps1 -Quick`.
- **Note on `sdkconfig`**: Ignored by `.gitignore`. `Kconfig.projbuild` holds the canonical defaults.
