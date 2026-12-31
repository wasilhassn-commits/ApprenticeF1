
## Overview

Time to read your first sensor! A rotary encoder is a sensor that is used to measure angle. We like to use it to measure the speed and position of motors and servos.

---

## 1. Hands-on

1. Read the **STM32F103 Reference Manual** section on **Timer Encoder Interface Mode** (`TIMx->CNT`, 4× quadrature counting, and `IC1F`/`IC2F` input capture digital filtering).
2. Flash the Blue Pill QEI starter and observe live readings in **PlotJuggler**:
   ```bash
   python3 Tools/sim/telemetry_bridge.py --serial /dev/ttyUSB0 --fields angle,raw_vel,ema_vel
   ```
   In PlotJuggler: **Streaming -> UDP Server** -> Port `9872`, Protocol `JSON`, Timestamp field `t`.

---

## 2. New Feature Build (In Your Fork)

Sync your fork with `upstream` (`git fetch upstream && git merge upstream/main`) so you get the new task 2 files (make sure you can see `App/BSP`). Do each of the following tasks on a different commit (but on the same branch). Remember to never commit on main.
### 2.1 Encoder Driver (`App/Drivers/encoder/`)

- Design your own documented `encoder.h` and implement `encoder.c` using **only** `App/BSP/qei.h` and `TIM_HandleTypeDef*`
- Handle **16-bit wraparound** (`0 <-> 65535`) cleanly for continuous positive and negative angles (`4096` CPR on `TIM3`).
- Compute angular velocity (`deg/s`) from explicit `dt` passed by the caller (no `HAL_GetTick()` inside the driver).
- Add `tests/test_encoder.c` (linking `app_encoder` + `tests/mock_qei_sync.c` under ASan/UBSan) covering forward/backward wraparound and velocity math, and register it in `CMakeLists.txt`.
- Commit, push, and **open a Draft PR** (`Fixes #N`) so your mentor can glance at your `encoder.h` API early without blocking you.

### 2.2 PlotJuggler Telemetry & EMA Filter (`App/Modules/ema/`)

- Wire `Telemetry_PackFrame` -> `UART_SendBytes` in your sim app, then run
  ```bash
  python3 Tools/sim/telemetry_bridge.py --fields angle,raw_vel,ema_vel
  ```
- Watch `raw_vel` in PlotJuggler during a normal `tap 0` move (`0° → +45°`): observe the ±1 tick vibration spikes.
- Design your own pure-C, documented EMA filter inside `App/Modules/ema/` (**zero** HAL, FreeRTOS, QEI, or encoder includes).
- Add `tests/test_ema.c` to `ctest` (convergence, step response, reset, invalid `alpha`/`NaN`), tune your smoothing factor in PlotJuggler, and commit.

### 2.3 Overspeed / Disturbance Guard

One of the basic applications of sensors is safety. We can approximate the servo position using a profiler, but if something we don't intend moves the servo *externally*, the profiler will have no idea. 

- Try it: Test `cli.py shove 30` at `0°` (or `shove -30` at `+45°`): `prof.current` never changes a degree (`0°/s`), yet the physical arm gets thrown.
- Use your **filtered encoder velocity** to detect unexpected overspeed/disturbance (e.g., `|ema_vel| > 100°/s`), light `led_1` red, and safely retract/hold `0°` through `MotionTask` (respecting Task 1's single-owner rule, so no second task fighting the servo!).
- Confirm normal `60°/s` moves do **not** false-trip (unlike naive `raw_vel`), while `shove` does trip cleanly. Commit.

### 2.4 Quality Assurance Before you PR

When adding a branch, it is a good idea to test an edge case before it becomes an issue later on. In this case, let's say we want to inject an encoder disconnect to see what happens, so we can deal with the issue later on.

- **Quality assurance scenario:** Repeated hard impacts shake the encoder cable loose! In `cli.py`, run `shove 30` **three times in a row** (within `10 s` of each other; `reset` re-seats the cable), then run `tap 0`.
- Notice what happens: your overspeed check sees `0°/s` and assumes everything is safe, even though the robot is now blind!
- Add **stale/frozen-encoder detection**: light `led_1` red and retract safely to `0°` through `MotionTask`. Do **not** false-trip when legitimately parked at `0°` or `+45°`!
- Commit, verify `ctest` + `python3 Tools/sim/check_task1.py --spawn` both pass, and make a PR.

---

## Constraints & Do-Not-Touch List
- Do **not** modify `Sim/`, `App/BSP/`, `App/Src/profiler.c`, `App/Src/telemetry.c`, or `Tools/sim/`.
- Do **not** break `check_task1.py` (keep the `±60°` limit switch behavior working).
- Document units, preconditions, overflow assumptions, and invalid-input behavior clearly in both `encoder.h` and `ema.h`.
- Use Doxygen comments in your headers
- Put units inside variable names (e.g., `angle_deg` instead of just `angle`, or `omega_deg_s` instead of just `omega`). 