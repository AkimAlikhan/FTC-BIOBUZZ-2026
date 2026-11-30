package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Flywheel + intake + gate + hood, shared by TeleOp and Auto.
 *
 * The shooter is fixed to the robot and shoots straight forward. The WHOLE ROBOT turns to aim.
 *
 * Call update(pose) every loop. It:
 *   - picks the hive target (LOW / HIGH cell; blue is point-mirrored),
 *   - computes aimHeading(): the field heading the robot must face to shoot,
 *   - runs the shot: AIMING -> GATE_WAIT -> SHOOT -> RESET -> IDLE.
 *
 * shoot() starts a shot. While isBusy(), the OpMode must turn the robot to aimHeading()
 * (with HeadingPID) and report setAimReady(headingPID.atTarget()) every loop.
 * AIMING (flywheel spinning up + robot turning) ends when the robot is lined up AND the
 * flywheel is at speed; or after AIM_TIMEOUT_SEC, so a shot can never hang.
 * While IDLE, the intake runs at setIntake(power).
 */
public class Shooter {

    // ── Hive targets, written for RED. Blue = mirrored through the field center
    // (x -> 144 - x, y -> 144 - y).
    // y: which cell, with a buffer so it can't flip back and forth near the middle:
    //   aiming LOW  -> switch to HIGH only when robot y > SWITCH_TO_HIGH_Y
    //   aiming HIGH -> switch to LOW  only when robot y < SWITCH_TO_LOW_Y
    //   at the start (nothing chosen yet): HIGH if y >= SPLIT_Y, else LOW
    public static double RED_LOW_Y  = 54;
    public static double RED_HIGH_Y = 144 - 54;  // = 90
    public static double SWITCH_TO_HIGH_Y = 82;
    public static double SWITCH_TO_LOW_Y  = 62;
    public static double SPLIT_Y          = 72;
    // x (same for LOW and HIGH):
    //   AIM_X_MIDDLE when MIDDLE_X_MIN < robot x < MIDDLE_X_MAX, otherwise AIM_X
    public static double AIM_X        = 58;
    public static double AIM_X_MIDDLE = 61;
    public static double MIDDLE_X_MIN = 48;
    public static double MIDDLE_X_MAX = 72;

    // ── Flywheel (1 motor). Gains live in FlywheelPIDF (tune with "TUNE: Flywheel PIDF"). ─
    public static double AT_SPEED_TOLERANCE = 80; // ticks/s
    public static DcMotorSimple.Direction FLYWHEEL_DIR = DcMotorSimple.Direction.REVERSE;

    // ── Shot timing (2025-26 values) ─────────────────────────────────────────
    public static double REV_TIMEOUT_SEC  = 2.0;  // max wait for flywheel to reach speed
    public static double AIM_TIMEOUT_SEC  = 1.5;  // max time for turning + spin-up, then shoot anyway
    public static double GATE_WAIT_SEC    = 0.15; // gate opening, before the intake feeds
    // Feeding, one ball at a time, so the flywheel can keep up:
    //   pulse: intake runs FEED_POWER until a ball hits the flywheel (its speed dips by
    //          SHOT_DIP from the highest speed seen during this pulse) -> intake stops at once.
    //          Safety: the pulse ends after FEED_PULSE_MAX_SEC even if no ball was seen.
    //   gap:   intake stopped until the flywheel is back in the window
    //          [target - RECOVER_BELOW, target + RECOVER_ABOVE] (not too slow, not overshooting),
    //          for at least GAP_MIN_SEC. GAP_MAX_SEC is only a safety, so a shot never hangs.
    //   last ball: intake runs FINAL_FEED_SEC so nothing is left inside.
    public static int    BALLS              = 4;
    public static double FEED_POWER         = 0.85;
    public static double SHOT_DIP           = 60;    // ticks/s drop = "a ball went in"
    public static double FEED_PULSE_MAX_SEC = 0.25;
    public static double GAP_MIN_SEC        = 0.02;
    public static double GAP_MAX_SEC        = 0.4;
    public static double RECOVER_BELOW      = 110;    // ticks/s below target that is OK to feed
    public static double RECOVER_ABOVE      = 100;    // ticks/s above target that is OK to feed
    public static double FINAL_FEED_SEC     = 0.35;

    // ── Intake (2 motors, same direction) ────────────────────────────────────
    public static DcMotorSimple.Direction INTAKE_LEFT_DIR  = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction INTAKE_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;

    // ── Gate + hood ──────────────────────────────────────────────────────────
    public static double GATE_OPEN  = 0.91;
    public static double GATE_CLOSE = 0.75;
    public static double HOOD_POS   = 0.3;  // used while USE_HOOD_LUT is false
    public static boolean USE_HOOD_LUT = true;  // true = hood from LUT_HOOD by distance

    // ── Flywheel speed: fixed for every distance for now ────────────────────
    public static double  FIXED_VELOCITY = 1200;  // ticks/s, used while USE_VEL_LUT is false
    public static boolean USE_VEL_LUT    = true;  // true = speed from LUT_VEL by distance

    // The shooter's center is this far behind the robot center (for the LUT distance).
    private static final double SHOOTER_OFFSET_INCHES = 25.83 / 25.4;

    // ── LUT: distance shooter→target (in) → flywheel velocity / hood ─
    // Fill these from "TUNE: LUT Finder". LUT_DIST must be increasing; all rows the same length.
    // Measured on the field. Below 25 in uses the 25 in values, above 55 in uses the 55 in values.
    public static double[] LUT_DIST = { 25,   30,   35,   40,   45,   50,   55   };
    public static double[] LUT_VEL  = { 1125, 1125, 1175, 1200, 1225, 1250, 1275 };
    public static double[] LUT_HOOD = { 0.64, 0.74, 0.78, 0.78, 0.78, 0.78, 0.78 };

    public enum State { IDLE, AIMING, GATE_WAIT, SHOOT, RESET }

    private final DcMotorEx flywheel, intakeLeft, intakeRight;
    private final Servo hood, gate;

    private boolean isRed = true;
    private State state = State.IDLE;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime pulseTimer = new ElapsedTime();
    private int ballsFed = 0;
    private boolean feeding = false;   // in SHOOT: true = pulse, false = gap
    private double pulsePeakVel = 0;   // highest flywheel speed during the current pulse
    private int ballsDetected = 0;
    private double manualIntake = 0;
    private final FlywheelPIDF flywheelPIDF = new FlywheelPIDF();

    // Manual overrides (LUT Finder). null = use the LUT.
    private Double velOverride = null, hoodOverride = null;

    private boolean aimReady = false;
    private double aimHeading = 0;

    // Last-loop values, for telemetry.
    private boolean aimingHigh;
    private boolean cellChosen = false;
    private int cellSwitches = 0;
    private double targetX, targetY, realDist;
    private double targetVel, flyVel, flyPower, hoodPos;

    public Shooter(HardwareMap hw) {
        flywheel = hw.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(FLYWHEEL_DIR); // also flips getVelocity(), so the speed loop stays positive
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPower(0);

        intakeLeft  = hw.get(DcMotorEx.class, "intakeLeft");
        intakeRight = hw.get(DcMotorEx.class, "intakeRight");
        intakeLeft.setDirection(INTAKE_LEFT_DIR);
        intakeRight.setDirection(INTAKE_RIGHT_DIR);
        // Stop instantly when a feed pulse ends, so a second ball doesn't coast in.
        intakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        hood = hw.get(Servo.class, "turnAngle");
        gate = hw.tryGet(Servo.class, "gate");
        hood.setPosition(HOOD_POS);
        setGate(GATE_CLOSE);
    }

    public void setAlliance(boolean red) {
        isRed = red;
        cellChosen = false;
    }

    /** Starts a shot if one isn't already running. */
    public void shoot() {
        if (state == State.IDLE) {
            aimReady = false;
            setState(State.AIMING);
        }
    }

    /** Field heading (rad) the robot must face to shoot at the current hive cell. */
    public double aimHeading() { return aimHeading; }

    /** Report every loop while isBusy(): true once the robot faces aimHeading(). */
    public void setAimReady(boolean ready) { aimReady = ready; }

    public boolean isBusy() { return state != State.IDLE; }

    /** Use these instead of the LUT (pass null to go back to the LUT). For finding LUT values. */
    public void setOverride(Double flywheelVel, Double hood) {
        velOverride = flywheelVel;
        hoodOverride = hood;
    }

    /** Distance from the shooter to the hive cell, last loop. */
    public double distance() { return realDist; }
    /** The hive cell being aimed at (field coordinates). */
    public double targetX() { return targetX; }
    public double targetY() { return targetY; }
    /** true = robot is above the split line (y >= 72 in red terms), so it aims at the HIGH cell. */
    public boolean aimingHigh() { return aimingHigh; }
    public double targetVelocity() { return targetVel; }
    public double flywheelVelocity() { return flyVel; }
    public double hoodPosition() { return hoodPos; }

    public State state() { return state; }

    /** Intake power used while not shooting (+ = in). */
    public void setIntake(double power) { manualIntake = power; }

    /** Turns everything off and cancels any shot. */
    public void stop() {
        setState(State.IDLE);
        manualIntake = 0;
        flywheel.setPower(0);
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        setGate(GATE_CLOSE);
    }

    public void update(Pose pose) {
        // ── Target: point-mirror the robot into red coordinates, choose, mirror back ─
        double redFrameX = isRed ? pose.x() : 144 - pose.x();
        double redFrameY = isRed ? pose.y() : 144 - pose.y();

        if (!cellChosen) {
            aimingHigh = redFrameY >= SPLIT_Y;
            cellChosen = true;
        } else if (!aimingHigh && redFrameY > SWITCH_TO_HIGH_Y) {
            aimingHigh = true;
            cellSwitches++;
        } else if (aimingHigh && redFrameY < SWITCH_TO_LOW_Y) {
            aimingHigh = false;
            cellSwitches++;
        }
        double redX = (redFrameX > MIDDLE_X_MIN && redFrameX < MIDDLE_X_MAX) ? AIM_X_MIDDLE : AIM_X;
        double redY = aimingHigh ? RED_HIGH_Y : RED_LOW_Y;
        targetX = isRed ? redX : 144 - redX;
        targetY = isRed ? redY : 144 - redY;

        // ── Aim heading: the robot's front must point at the cell (the shooter shoots forward).
        // The shooter sits on the robot's center line, so aiming the robot center works.
        aimHeading = Math.atan2(targetY - pose.y(), targetX - pose.x());

        // ── Distance from the shooter to the cell (for the LUT) ──
        double h = pose.heading();
        double shooterX = pose.x() - SHOOTER_OFFSET_INCHES * Math.cos(h);
        double shooterY = pose.y() - SHOOTER_OFFSET_INCHES * Math.sin(h);
        realDist = Math.hypot(targetX - shooterX, targetY - shooterY);

        targetVel = velOverride != null ? velOverride : (USE_VEL_LUT ? lut(LUT_DIST, LUT_VEL, realDist) : FIXED_VELOCITY);
        hoodPos = hoodOverride != null ? hoodOverride : (USE_HOOD_LUT ? lut(LUT_DIST, LUT_HOOD, realDist) : HOOD_POS);
        hood.setPosition(hoodPos);

        // ── Shot sequence ────────────────────────────────────────────────────
        flyVel = flywheel.getVelocity();
        double intake = 0;
        switch (state) {
            case IDLE:
                intake = manualIntake;
                break;
            case AIMING: {   // robot turning to aimHeading + flywheel spinning up
                boolean atSpeed = Math.abs(targetVel - flyVel) < AT_SPEED_TOLERANCE || timer.seconds() > REV_TIMEOUT_SEC;
                if ((aimReady && atSpeed) || timer.seconds() > AIM_TIMEOUT_SEC) setState(State.GATE_WAIT);
                break;
            }
            case GATE_WAIT:
                setGate(GATE_OPEN);
                if (timer.seconds() > GATE_WAIT_SEC) setState(State.SHOOT);
                break;
            case SHOOT: {
                boolean lastBall = ballsFed >= BALLS - 1;
                if (feeding) {
                    intake = FEED_POWER;
                    if (lastBall) {                              // last ball: clear everything
                        if (pulseTimer.seconds() > FINAL_FEED_SEC) {
                            ballsFed++;
                            setState(State.RESET);
                        }
                    } else {                                     // one ball: stop when it hits
                        pulsePeakVel = Math.max(pulsePeakVel, flyVel);
                        boolean ballHit = pulsePeakVel - flyVel > SHOT_DIP;
                        if (ballHit || pulseTimer.seconds() > FEED_PULSE_MAX_SEC) {
                            if (ballHit) ballsDetected++;
                            ballsFed++;
                            intake = 0;                          // stop right now
                            feeding = false;
                            pulseTimer.reset();
                        }
                    }
                } else {                                         // gap: wait for the flywheel
                    double err = flyVel - targetVel;
                    boolean inWindow = err > -RECOVER_BELOW && err < RECOVER_ABOVE;
                    double t = pulseTimer.seconds();
                    if ((inWindow && t > GAP_MIN_SEC) || t > GAP_MAX_SEC) {
                        feeding = true;
                        pulsePeakVel = flyVel;
                        pulseTimer.reset();
                    }
                }
                break;
            }
            case RESET:
                // close gate, stop flywheel, stop intake
                setGate(GATE_CLOSE);
                manualIntake = 0;
                setState(State.IDLE);
                break;
        }
        intakeLeft.setPower(intake);
        intakeRight.setPower(intake);

        if (state == State.IDLE) {
            flywheelPIDF.reset();
            flyPower = 0;
        } else {
            flyPower = flywheelPIDF.calculate(targetVel, flyVel);
        }
        flywheel.setPower(flyPower);
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Target", "%s (%.0f, %.0f)   cell switches: %d", aimingHigh ? "HIGH" : "LOW", targetX, targetY, cellSwitches);
        t.addData("Distance", "%.1f in", realDist);
        t.addData("Aim heading", "%.1f°%s", Math.toDegrees(aimHeading), isBusy() ? (aimReady ? "  (lined up)" : "  (turning...)") : "");
        t.addData("Hood", "%.2f%s", hoodPos, hoodOverride != null ? " (manual)" : "");
        t.addData("Shooter", state == State.SHOOT
                ? "SHOOT (ball " + Math.min(ballsFed + 1, BALLS) + " of " + BALLS + ", " + ballsDetected + " seen hitting)"
                : state.toString());
        t.addData("Flywheel", "target %.0f  actual %.0f  pwr %.2f", targetVel, flyVel, flyPower);
    }

    private void setState(State s) {
        state = s;
        timer.reset();
        if (s == State.SHOOT) {          // first ball goes right away (flywheel is already at speed)
            ballsFed = 0;
            ballsDetected = 0;
            feeding = true;
            pulsePeakVel = flyVel;
            pulseTimer.reset();
        }
    }

    private void setGate(double pos) {
        if (gate != null) gate.setPosition(pos);
    }

    /** Linear interpolation of ys over xs (xs increasing, same length). Clamped at both ends. */
    public static double lut(double[] xs, double[] ys, double x) {
        int n = Math.min(xs.length, ys.length);
        if (n == 0) return 0;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[n - 1]) return ys[n - 1];
        int i = 0;
        while (xs[i + 1] < x) i++;
        double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
        return ys[i] + t * (ys[i + 1] - ys[i]);
    }
}
