# crazyflie-fw-patches

Minimal Kalman EKF firmware patches and flight-hardening scripts for indoor **Crazyflie 2.1 + Flow deck v2** (and Multi-ranger) flight.

> **Note:** These are field-tested improvements, not a "completely solved" fix — there is still room to tune and push both the EKF gating and takeoff/floor handling further. Experiments and PRs are welcome.

---

## 1. Clutter-Immune Downward ToF & Baro Fallback (`patches/kalman_tof_gate.patch`)

### Problem
- Flying over a box, cable, or table edge causes a sudden step in the downward VL53L1x rangefinder, making the stock Kalman filter shoot upward on the leading edge and dive off the back edge.
- Stock `kalmanCoreUpdateWithBaro` resets altitude to `0` whenever local barometric pressure is above `1013.25 hPa` (`baroReferenceHeight < 1`).

### What the patch changes
- **Surface-offset tracker (`mm_tof.c`)**: Absorbs obstacle step-ups into `tofFloorOffset` and drains it on the back edge, keeping ±2 mm laser altitude hold over raised surfaces instead of drifting on baro alone.
- **Flow-height compensation (`mm_flow.c`)**: Uses `z_g = S[Z] - floorOffset` and freezes flow-to-Z coupling over obstacles so horizontal velocity stays accurate over boxes.
- **Zero-bias baro fallback (`estimator_kalman.c`)**: Continuously tracks baro bias while ToF is valid and feeds `kalmanCoreUpdateWithAbsoluteHeight` when ToF is gated/disabled.

### Apply & flash
From your `crazyflie-firmware` checkout:

```bash
git apply /path/to/crazyflie-fw-patches/patches/kalman_tof_gate.patch
make cf2_defconfig
make -j$(nproc)
make cload
```

### Live parameters (`kalman.*`)
All defaults are backwards-compatible (`0` restores stock behavior):

| Parameter | Default | Purpose |
|---|---:|---|
| `kalman.tofGate` | `0.035` m | Innovation gate to absorb step-ups into `tofFloorOffset` (`0` = stock; use `0.025` when crossing boxes, `0.0` for landing) |
| `kalman.tofStd` | `0.005` m | Minimum ToF `stdDev` while flying (`0` = stock `0.0025` m) |
| `kalman.tofDisable` | `0` | Set `1` to ignore downward ToF in flight (holds IMU + calibrated baro) |
| `kalman.useBaro` | `1` | Enable zero-bias calibrated baro fallback when ToF is gated/disabled |

---

## 2. Crisp Decked Takeoff & Bad-Floor Hardening (`examples/hardened_takeoff.py`)

### Takeoff wobble
A Crazyflie 2.1 with Flow + Multi-ranger decks hovers around `~46,000` motor thrust, whereas stock `posCtlPid.thrustBase` is `36,000` (bare drone) and `cflib`'s `MotionCommander` climbs at `0.2 m/s`. Starting 10,000 below hover makes the drone scrape on the floor for ~0.7 s while `vzKi` winds up and the velocity PID rocks pitch/roll.

- Setting `posCtlPid.thrustBase = 47000` before lift-off and climbing at `0.5 m/s` cuts takeoff pitch wobble from **`~30°` down to `~10°`** (measured on CF 2.1 + Flow v2 + Multi-ranger).
- Apply soft flight limits (`posCtlPid.rpLimit`, `posCtlPid.zVelMax`, `velCtlPid.vzKp`) **after** takeoff so lift-off keeps full thrust authority, while smooth/glossy floors can't wind up the velocity PID into a runaway sprint.

### Run the example
```bash
python examples/hardened_takeoff.py
```

Key flags: `--uri`, `--height 0.3`, `--duration 8`, `--thrust-base 47000`, `--rp-limit 6.0`.

---

## License
MIT
