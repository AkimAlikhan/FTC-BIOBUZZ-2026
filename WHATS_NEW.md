# What's new this season (2026-27 BIOBUZZ)

This file explains every new library, tool and file in the project, and how to use each one.
For step-by-step details it points to the other guides:

| Guide | Read it for |
|---|---|
| [PEDRO3_NOTES.md](PEDRO3_NOTES.md) | Pedro 3.0 code, Driver Hub config names, Pedro 2.x → 3.0 cheat sheet |
| [TUNING_GUIDE.md](TUNING_GUIDE.md) | Tuning the robot in order: drivetrain, odometry, Foresight, flywheel, LUT, heading |
| [PANELS_GUIDE.md](PANELS_GUIDE.md) | Tuning live in the browser with Panels |
| [SLOTH_GUIDE.md](SLOTH_GUIDE.md) | Uploading code in ~2 seconds |

---

## 1. Libraries

They're all listed in `build.dependencies.gradle` (SDK, Pedro, Panels) and `TeamCode/build.gradle` (Sloth).
After you change either file: **Sync Gradle**, then do one **full install**. Sloth can't send library changes.

| Library | Version | What it does for us |
|---|---|---|
| FTC SDK | 12.0.0 | The new season's robot controller software |
| Pedro Pathing (`com.pedropathing:revhub`) | 3.0.2 | Drives paths in Auto, odometry, field-centric TeleOp |
| Pedro AutoTune (`com.pedropathing:tuning`) | 1.0.3 | A web page on the robot that tunes Pedro for you |
| Panels (`com.bylazar:fullpanels`) | 1.0.20 | Change numbers and watch graphs live in a browser |
| Sloth (`dev.frozenmilk.sinister:Sloth` + `Load` plugin) | 0.3.2 | Uploads code changes in ~2 s instead of 30–60 s |

### 1.1 FTC SDK 12.0
This is the new season's SDK. Our code uses it the same way as last season (`OpMode`, `hardwareMap`, `gamepad1`,
`telemetry`). Two SDK features are new to our code:

- **Bulk caching.** Without it, every motor or encoder read is a separate message to the hub. With it, the hub
  sends all its motor data in **one** read per loop, so loops are faster. The flywheel PIDF, ball detection and
  heading PID all react sooner. Our helper turns it on:
  ```java
  Hubs.bulkCachingAuto(hardwareMap);   // first line of init()
  ```
  `AUTO` mode refreshes the data by itself, so nothing else in the code has to change. **Every new OpMode
  should start with this line.**
- **Blackboard.** A map that survives from one OpMode to the next, until the Robot Controller app restarts. Auto
  saves the robot's last pose and alliance in it, and TeleOp reads them, so TeleOp knows where the robot is:
  ```java
  Field.savePose(blackboard, follower.pose(), IS_RED);   // in Auto, every loop and in stop()
  Pose p = Field.loadPose(blackboard);                   // in TeleOp: null if no Auto ran
  boolean red = Field.loadRed(blackboard, true);
  ```

### 1.2 Pedro Pathing 3.0
Pedro moves the robot along paths and knows where it is on the field (from the Pinpoint odometry). Version 3.0
was rewritten, so last season's Pedro code and tuning numbers **don't carry over**.

**The big change: Foresight.** Pedro 2.x needed you to tune five separate PIDFs (translational, heading, drive,
and so on). In 3.0 one controller, **Foresight**, does all of it, and AutoTune measures its numbers for you.

**Where it's set up:** `pedro/Constants.java` holds three configs:
- `drivetrainConfig`: the 4 motor names and directions.
- `localizerConfig`: the Pinpoint pod offsets and directions.
- `foresightConfig`: the tuned Foresight numbers.

AutoTune generates all three; you paste them in.

**How to use it in code:**
```java
import static com.pedropathing.api.Paths.line;

Follower follower = Constants.create(hardwareMap);          // init()
follower.setPose(new Pose(32.361, 133.281, Math.toRadians(-90)));

follower.update();                                          // FIRST thing in EVERY loop()
Pose pose = follower.pose();                                // where the robot is now

// A straight path that keeps the heading at -90°:
Path p = line(new Pose(32.361, 133.281), new Pose(11.609, 122.178))
        .constant(Math.toRadians(-90));
follower.follow(p);
if (!follower.isBusy()) { /* path finished: go to the next step */ }
```

**Heading options on a path:**
- `.constant(h)`: keep one heading.
- `.linear(h1, h2)`: turn smoothly from `h1` to `h2`.
- `.tangent()`: face the way you're driving.
- `.reverseTangent()`: drive backwards along the path.

Curves use `curve(start, control, end)`.

**Slow down one path:**
```java
.with(Constants.foresightConfig.maxPathSpeed.at(0.5))
```

**Rules:**
- **Units:** inches; headings in radians (`Math.toRadians(deg)`).
- **Field:** 0–144. Blue = red rotated 180° about the center (`Field.pose(red, x, y, deg)` does it for you).
- **Driving by hand:**
  - `follower.manual(new DrivePowers(forward, strafe, turn))`.
  - **+strafe = LEFT**, **+turn = counter-clockwise**, so the gamepad X axes get a minus sign.
- **No path callbacks anymore.** Autos are a `switch` over steps (see `RedAuto3.java`).

The full 2.x → 3.0 table is in [PEDRO3_NOTES.md](PEDRO3_NOTES.md).

### 1.3 Pedro AutoTune
A web page the robot hosts. It runs the tuning routines and gives you config code to paste.

1. Install the app (full install), then connect the laptop to the **robot's Wi-Fi**.
2. Open **http://192.168.43.1:10158**.
3. Run the tuners **in this order** (they're listed in `pedro/Tuning.java`):

| Step | Tuner | Paste the result into |
|---|---|---|
| 1 | **1. Mecanum Tuner** | `drivetrainConfig` |
| 2 | **2. Pinpoint Tuner** | `localizerConfig` |
| 3 | **4. Tests**: Localization, Odometry, Pose. Check the odometry is right **before** step 4. | nothing (check only) |
| 4 | **3. Foresight Tuner** | `foresightConfig` |
| 5 | **4. Tests**: Hold, Line, Curve | nothing (final check) |

Our Foresight is already tuned. Re-run step 4 only if the robot's weight, wheels or motors change.
Details: [TUNING_GUIDE.md](TUNING_GUIDE.md) sections 1–2.

### 1.4 Panels
A dashboard in the browser, served by the robot. You can change `public static` numbers **while an OpMode is
running** and see values as live graphs. No redeploy is needed.

- **Open it:** robot Wi-Fi, then **http://192.168.43.1:8001**.
- **Configurables tab:** every `public static` field of a class marked `@Configurable`. Click a value, type a new
  one, press Enter, and the robot uses it immediately. Already tunable:
  - `Shooter`
  - `FlywheelPIDF`
  - `FlywheelMotors`
  - `HeadingPID`
  - `SyncedServos`
- **Graph tab:** tick values to plot them over time (flywheel target and actual, heading error, and so on).
- **Panels changes are not saved.** When a number works, copy it into the Java file.

**Make your own class tunable:**
```java
@Configurable                       // import com.bylazar.configurables.annotations.Configurable
public class Intake {
    public static double POWER = 0.8;   // must be public static and NOT final
}
```

**Graph any number:**
```java
Graphs.add("Intake current", amps);   // anywhere in the loop
Graphs.send();                        // once, at the end of loop()
```

Full walkthrough: [PANELS_GUIDE.md](PANELS_GUIDE.md).

### 1.5 Sloth
Sends **only your TeamCode changes** to the robot in about 2 seconds, instead of reinstalling the whole app.

- **One-time setup** (in [SLOTH_GUIDE.md](SLOTH_GUIDE.md)):
  1. Do one full install.
  2. Delete any OnBotJava files from the robot.
  3. Add a `deploySloth` run configuration.
  4. Add `removeSlothRemote` before the normal install.
- **Every day:** pick **deploySloth** → Run ▶. Then **stop and restart the OpMode**: Sloth swaps the code in
  when an OpMode ends.
- **Use a full install (TeamCode ▶) instead** when you:
  - change a `build.gradle` file or a library,
  - change code outside the `teamcode` package,
  - see something weird after a Sloth deploy.

---

## 2. Our new code

All of it is in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`.

### Subsystems (`subsystems/`): pieces every OpMode reuses
| File | What it is | How to use it |
|---|---|---|
| `Shooter.java` | The whole shooting sequence: picks the hive cell, sets flywheel speed from the LUT, opens the gate, feeds balls one by one | `shooter.update(pose)` every loop. `shooter.shoot()` starts a volley. Each loop while it's busy, turn the robot to `shooter.aimHeading()` and pass `shooter.setAimReady(headingPID.atTarget())`. `shooter.addTelemetry(telemetry)` shows the shooter's status |
| `FlywheelMotors.java` | The 2 flywheel motors on one wheel. Same power to both; speed = the **higher** of the 2 encoders. If one encoder dies, the other still works | Used by `Shooter`. `getVelocity()`, `velocity1()`, `velocity2()`. `encoderWarning()` says when they disagree |
| `FlywheelPIDF.java` | Holds the flywheel at its target speed (`KF` feedforward + `KP`, `KI`, `KD`) | Used by `Shooter`. Tune with **TUNE: Flywheel PIDF** |
| `HeadingPID.java` | Turns the whole robot to face a heading (we aim by turning the robot) | `turn = headingPID.calculate(heading, target, omega)` → `follower.manual(new DrivePowers(0, 0, turn))`. `atTarget()` is true once it has settled |
| `SyncedServos.java` | The flower arm: 2 mirrored servos on one shaft, each with its own calibrated LOW/HIGH | `arm.set(0)` = down (LOW), `arm.set(1)` = up (HIGH). Calibrate with **TUNE: Synced Servos** |
| `Field.java` | Red → blue mirroring, plus the Auto → TeleOp pose handoff | `Field.pose(red, x, y, deg)`, `savePose`, `loadPose`, `loadRed` |
| `Hubs.java` | Turns on bulk caching | `Hubs.bulkCachingAuto(hardwareMap)` first in `init()` |
| `Graphs.java` | Sends numbers to the Panels Graph tab | `Graphs.add(name, value)`, then `Graphs.send()` |

### OpModes (`opmodes/`)
| Driver Hub name | What it's for |
|---|---|
| **TeleOp** | Match TeleOp (controls in the table below) |
| **RED / BLUE AUTO 2** | Waits 9 s → shoots the preload → drives one path |
| **RED / BLUE AUTO 3** | Shoot → intake → back and forth at (9, 10) / (20, 20) → shoot at (24, 24) → park |
| **AUTO-MLP-RED** | (9, 84) → (9, 110), then stops |
| **TEST: TeleOp (start 24,24)** | TeleOp that starts at (24, 24, 90°), for practice |
| **TEST: Flywheel Motors** | Check both flywheel motor directions and both encoders |
| **TUNE: Flywheel PIDF** | Tune the flywheel speed control |
| **TUNE: Heading PID** | Tune turning to aim |
| **TUNE: LUT Finder (start 24,24)** | Find the best flywheel speed at each distance → `LUT_DIST` / `LUT_VEL` |
| **TUNE: Servo Positions** | Find the gate's open/close positions |
| **TUNE: Synced Servos** | Calibrate the flower arm's LOW/HIGH for each servo |

**TeleOp controls**

| Button | What it does |
|---|---|
| Left stick | Drive (field-centric) |
| Right stick | Turn |
| **L1** | Shoot: the robot turns to the hive by itself, and you can still drive with the left stick |
| **R2 / L2** | Intake in / out |
| **R1** | Flower arm down / up (toggle) |
| **Triangle (△)** | Reset the pose to (24, 24, 90°); blue uses the mirrored pose |
| **D-pad ← / → (in init)** | Alliance: ← red, → blue |

---

## 3. A normal work session

1. Robot on. Laptop on the robot's Wi-Fi.
2. Change code → **deploySloth** → restart the OpMode.
3. Tuning numbers? Open **Panels** (`:8001`), change them live, watch the Graph, then copy the good values
   into the Java file.
4. Pedro drives badly after a hardware change? Use **AutoTune** (`:10158`).
5. Commit and push when it works.
