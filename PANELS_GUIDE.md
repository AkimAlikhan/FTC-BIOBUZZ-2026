# Tuning everything in Panels

Panels is a web page the robot hosts. You change values **while an OpMode runs** and watch graphs live,
with no redeploy.

## Connect
1. Robot on, laptop on the **robot's Wi-Fi**.
2. Open **http://192.168.43.1:8001** in a browser (Chrome works best).
3. Start an OpMode from the Driver Hub (Panels also has an OpMode control page).

The tabs you'll use:
- **Configurables:** every `public static` value in the tunable classes. Click a value, type, press Enter.
- **Graph:** pick values to plot over time.
- **Telemetry:** the same lines the Driver Hub shows.

## Two rules
1. **Panels changes are NOT saved.** When you're happy, copy the number into the Java file, then `deploySloth`.
   Write values down as you go: an app restart resets them.
2. Most values apply **instantly** (gains, timings, LUT, aim points, servo ranges). A few are only read when an
   OpMode starts (motor directions and names). After changing those, stop and restart the OpMode.
   `TEST: Flywheel Motors` is the exception: it re-applies directions every loop.

## What's tunable (Configurables tab)

| Class | Values |
|---|---|
| `FlywheelMotors` | `DIR_1`, `DIR_2` (motor directions), `NAME_1`, `NAME_2` |
| `FlywheelPIDF` | `KF`, `KP`, `KI`, `KD`, `I_ZONE` |
| `Shooter` | `LUT_DIST` / `LUT_VEL`, `GATE_OPEN` / `GATE_CLOSE`, feed (`FEED_POWER`, `SHOT_DIP`, `RECOVER_BELOW/ABOVE`, `GAP_MIN/MAX_SEC`, `FINAL_FEED_SEC`), aim timing (`AIM_TIMEOUT_SEC`, `GATE_WAIT_SEC`, `AT_SPEED_TOLERANCE`), hive aim points, `INTAKE_*_DIR` |
| `HeadingPID` | `KP`, `KI`, `KD`, `KS`, `KS_FADE_DEG`, `MAX_TURN`, `TOLERANCE_DEG`, `SETTLE_SEC` |
| `SyncedServos` | `A_LOW`, `A_HIGH`, `B_LOW`, `B_HIGH` (flower arm) |

If Panels can't edit a field type (for example the arrays or the direction enums), use the gamepad
tuner for that one instead.

---

## 1. Flywheel directions (`TEST: Flywheel Motors`)
1. Start **TEST: Flywheel Motors**. Configurables → **FlywheelMotors**.
2. Hold **□** (motor 1 alone): if the wheel spins the wrong way, flip `DIR_1` (FORWARD ↔ REVERSE). It applies at once.
3. Hold **○** (motor 2 alone): same, with `DIR_2`.
4. Hold **R2** (both): Graph → **Flywheel velocity** must go **up** (positive). Note the top speed (`Vmax`).
5. Copy `DIR_1` / `DIR_2` into `FlywheelMotors.java`.

## 2. Flower arm (`TUNE: Synced Servos`)
Use the gamepad steps (each servo alone: A LOW, A HIGH, B LOW, B HIGH, then TEST). You can also type the four
values in Configurables → **SyncedServos**. In the TEST step, typing a value moves the arm live.
**Buzzing at an end** means the two servos disagree there: nudge one value by 0.01 at a time until it's quiet.
Copy the 4 numbers into `SyncedServos.java`.

## 3. Gate (`TUNE: Servo Positions`)
Find open/closed with the gamepad, or start TeleOp and type `Shooter.GATE_OPEN` / `GATE_CLOSE` and fire a shot to see it.

## 4. Flywheel PIDF (`TUNE: Flywheel PIDF`)
Graph: tick **Flywheel target**, **Flywheel actual**, **Flywheel power**.
1. Press ✕ to spin (target 1300; D-pad up/down changes it).
2. Configurables → **FlywheelPIDF**: set `KP = 0`, `KI = 0`, `KD = 0`.
3. **KF:** start at `1 / Vmax` (for example 1/2600 ≈ 0.00038; 2 motors means lower than the old 0.00041). Raise or lower it
   until *actual* settles just under *target* on the graph. Check at 1000 and 1700 too.
4. **KP:** raise it until *actual* climbs fast with no bouncing around *target*. If it oscillates, back off ~30%.
5. **Feed test:** hold ○ to feed balls. On the graph, each ball is a dip in *actual*. A small dip that recovers fast is good;
   if the dips are deep or slow to recover, raise KP a bit.
6. KD only if it still bounces; KI only if it always settles below target (tiny values).
7. Copy the gains into `FlywheelPIDF.java`.

## 5. Heading (`TUNE: Heading PID`)
Graph: tick **Heading error**, **Turn power**, **Turn rate**.
1. Press ✕ for the turn test (0 → ±45 → ±90 → 180 → 0), or □ to face the hive.
2. Configurables → **HeadingPID**:
   - **KS:** smallest turn power that actually moves the robot. *Heading error* stuck flat above 0 means KS is too low.
   - **KP:** faster turns. *Heading error* swinging past 0 and back means too much.
   - **KD:** brakes the turn. Raise it if it overshoots.
   - **KS_FADE_DEG:** if the robot rocks back and forth at the target, raise it.
   - **MAX_TURN:** lower it if big turns are too violent.
3. Good result: *Heading error* drops to ~0 quickly and stays flat. Copy the values into `HeadingPID.java`.

## 6. Shooting (TeleOp or `TUNE: LUT Finder`)
Graph: tick **Flywheel actual**, **Flywheel target**, **Distance to hive**, **Heading error**.
- **LUT:** use the LUT Finder (D-pad sets speed, ✕ records) and paste the printed `LUT_DIST` / `LUT_VEL` into `Shooter.java`.
  To try a whole new row live, type it into Configurables → **Shooter → LUT_VEL** (if arrays are editable).
- **Feed** (Configurables → **Shooter**), while shooting volleys and watching the graph:
  - Balls go in **two at a time**: lower `FEED_POWER`, or lower `SHOT_DIP` so the dip is seen sooner.
  - **Later balls fall short** (dips stack up, *actual* never gets back): lower `RECOVER_BELOW` or raise `GAP_MAX_SEC`.
  - **Too slow:** raise `RECOVER_BELOW`, lower `GAP_MAX_SEC`.
  - **Last ball left inside:** raise `FINAL_FEED_SEC`.
- **Aim:** if it waits too long before the first ball, lower `AIM_TIMEOUT_SEC` or raise `AT_SPEED_TOLERANCE`.

## When done
Copy every changed value into its Java file (the class name is the file name), `deploySloth`, then run a full
match test to confirm.
