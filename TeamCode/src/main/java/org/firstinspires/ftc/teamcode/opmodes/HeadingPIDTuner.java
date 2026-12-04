package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.Graphs;

import org.firstinspires.ftc.teamcode.subsystems.Hubs;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Field;
import org.firstinspires.ftc.teamcode.subsystems.HeadingPID;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.Locale;

/**
 * Tune HeadingPID (the robot turning to face the hive) live from gamepad 1.
 * Needs no Foresight. Starts at (24, 24, 90°) - place the robot there for the hive test.
 *
 * INIT:  DPAD LEFT = RED,  DPAD RIGHT = BLUE  (only matters for the hive test)
 *
 *   Cross (✕)          turn test: 0 -> +45 -> -45 -> +90 -> -90 -> +180 -> 0 (relative to the
 *                      heading when you press it), then stops. Press again to repeat / pause.
 *   Square (□)         face the hive cell and hold it (press again to stop)
 *   Circle (○)         stop turning
 *   Triangle (△)       reset the pose: red (24, 24, 90°), blue (120, 120, -90°)
 *   Sticks             drive / turn by hand while nothing else is running (robot-centric)
 *   DPAD LEFT / RIGHT  select a gain: kP, kI, kD, kS, max turn, kS fade (degrees)
 *   DPAD UP / DOWN     change it (live)
 *
 * Copy the printed line into subsystems/HeadingPID.java - values changed here are lost on restart.
 */
@TeleOp(name = "TUNE: Heading PID", group = "Tuning")
public class HeadingPIDTuner extends OpMode {

    public static double START_X = 24, START_Y = 24, START_HEADING_DEG = 90;
    private static final double[] STEPS_DEG = { 0, 45, -45, 90, -90, 180, 0 };
    public static double TIMEOUT_SEC = 3.0;

    private static final String[] GAINS = { "kP", "kI", "kD", "kS", "max turn", "kS fade deg" };
    private static final double[] GAIN_STEPS = { 0.001, 0.0005, 0.0002, 0.01, 0.05, 1.0 };

    private Localizer localizer;
    private Mecanum drivetrain;
    private Shooter shooter;
    private final HeadingPID pid = new HeadingPID();

    private enum Mode { MANUAL, SEQUENCE, HIVE }
    private Mode mode = Mode.MANUAL;
    private boolean isRed = true;

    private double baseHeading = 0;     // heading when the sequence started
    private int stepIndex = 0;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private double stepStartErrorSign = 0;
    private double overshoot = 0;
    private final String[] results = new String[STEPS_DEG.length];

    private int gain = 0;
    private boolean lastCross, lastSquare, lastCircle, lastTriangle, lastUp, lastDown, lastLeft, lastRight;

    @Override
    public void init() {
        Hubs.bulkCachingAuto(hardwareMap);   // faster loops
        localizer  = Constants.createLocalizer(hardwareMap);
        drivetrain = Constants.createDrivetrain(hardwareMap);
        shooter    = new Shooter(hardwareMap);
        for (int i = 0; i < results.length; i++) results[i] = "-";
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left)  isRed = true;
        if (gamepad1.dpad_right) isRed = false;
        telemetry.addLine("TUNE: Heading PID");
        telemetry.addData("ALLIANCE (hive test)", isRed ? "RED (dpad ◄)" : "BLUE (dpad ►)");
        telemetry.addLine("Place the robot at (24, 24) facing 90°.");
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setAlliance(isRed);
        localizer.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();
        double rate = localizer.velocity().omega;
        shooter.update(pose);   // computes the hive aim heading

        // ── Buttons ──────────────────────────────────────────────────────────
        if (gamepad1.cross && !lastCross) {
            if (mode == Mode.SEQUENCE) {
                mode = Mode.MANUAL;                       // pause
            } else {
                mode = Mode.SEQUENCE;
                baseHeading = pose.heading();
                stepIndex = 0;
                for (int i = 0; i < results.length; i++) results[i] = "-";
                startStep(pose);
            }
        }
        if (gamepad1.square && !lastSquare) {
            mode = (mode == Mode.HIVE) ? Mode.MANUAL : Mode.HIVE;
            pid.reset();
        }
        if (gamepad1.circle && !lastCircle) mode = Mode.MANUAL;
        if (gamepad1.triangle && !lastTriangle) {
            localizer.setPose(Field.pose(isRed, START_X, START_Y, START_HEADING_DEG));
        }

        if (gamepad1.dpad_right && !lastRight) gain = (gain + 1) % GAINS.length;
        if (gamepad1.dpad_left && !lastLeft)   gain = (gain + GAINS.length - 1) % GAINS.length;
        if (gamepad1.dpad_up && !lastUp)       change(gain, +GAIN_STEPS[gain]);
        if (gamepad1.dpad_down && !lastDown)   change(gain, -GAIN_STEPS[gain]);

        lastCross = gamepad1.cross; lastSquare = gamepad1.square; lastCircle = gamepad1.circle;
        lastTriangle = gamepad1.triangle;
        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;

        // ── Drive ────────────────────────────────────────────────────────────
        double target = Double.NaN;
        DrivePowers powers;
        if (mode == Mode.SEQUENCE) {
            target = baseHeading + Math.toRadians(STEPS_DEG[stepIndex]);
            powers = new DrivePowers(0, 0, pid.calculate(pose.heading(), target, rate));
            measureStep(pose);
        } else if (mode == Mode.HIVE) {
            target = shooter.aimHeading();
            powers = new DrivePowers(0, 0, pid.calculate(pose.heading(), target, rate));
        } else {
            pid.reset();
            powers = new DrivePowers(-gamepad1.left_stick_y * 0.5, -gamepad1.left_stick_x * 0.5,
                    -gamepad1.right_stick_x * 0.5);
        }
        drivetrain.drive(powers, true);

        Graphs.add("Heading error", Double.isNaN(target) ? 0 : pid.errorDeg());
        Graphs.add("Turn power", powers.turn());
        Graphs.add("Turn rate", Math.toDegrees(rate));

        // ── Telemetry ────────────────────────────────────────────────────────
        telemetry.addData("Mode", mode == Mode.SEQUENCE ? "TURN TEST (step " + (stepIndex + 1) + " of " + STEPS_DEG.length + ")"
                : mode == Mode.HIVE ? "FACING HIVE" : "manual (sticks)");
        telemetry.addData("Heading", "%.1f°", Math.toDegrees(pose.heading()));
        if (!Double.isNaN(target)) {
            telemetry.addData("Target", "%.1f°   error %+.1f°   %s", Math.toDegrees(norm(target)), pid.errorDeg(),
                    pid.atTarget() ? "ON TARGET" : "");
        }
        telemetry.addData("Turn rate", "%.0f°/s   turn power %.2f", Math.toDegrees(rate), powers.turn());
        if (mode == Mode.HIVE) {
            telemetry.addData("Hive cell", "(%.0f, %.0f)  distance %.0f in", shooter.targetX(), shooter.targetY(), shooter.distance());
        }
        telemetry.addLine();
        telemetry.addLine("Turn test results (time to settle, overshoot):");
        for (int i = 1; i < STEPS_DEG.length; i++) {
            telemetry.addLine(String.format(Locale.US, "  %+5.0f°  %s", STEPS_DEG[i], results[i]));
        }
        telemetry.addLine();
        for (int i = 0; i < GAINS.length; i++) {
            telemetry.addData((i == gain ? ">> " : "   ") + GAINS[i], "%.4f", get(i));
        }
        telemetry.addLine(String.format(Locale.US, "KP = %.4f; KI = %.4f; KD = %.4f; KS = %.3f; MAX_TURN = %.2f; KS_FADE_DEG = %.1f;",
                HeadingPID.KP, HeadingPID.KI, HeadingPID.KD, HeadingPID.KS, HeadingPID.MAX_TURN, HeadingPID.KS_FADE_DEG));
        telemetry.addLine("✕ turn test | □ face hive | ○ stop | △ reset pose | DPAD L/R pick | DPAD U/D change");
        telemetry.update();
        Graphs.send();
    }

    @Override
    public void stop() {
        if (drivetrain != null) drivetrain.stop();
        if (shooter != null) shooter.stop();
    }

    private void startStep(Pose pose) {
        stepTimer.reset();
        overshoot = 0;
        double target = baseHeading + Math.toRadians(STEPS_DEG[stepIndex]);
        stepStartErrorSign = Math.signum(Math.atan2(Math.sin(target - pose.heading()), Math.cos(target - pose.heading())));
        pid.reset();
    }

    private void measureStep(Pose pose) {
        // overshoot = how far past the target it went (error with the opposite sign to the start)
        double err = pid.errorDeg();
        if (stepStartErrorSign != 0) overshoot = Math.max(overshoot, -err * stepStartErrorSign);

        boolean done = pid.atTarget();
        boolean timeout = stepTimer.seconds() > TIMEOUT_SEC;
        if (stepIndex == 0) {                       // step 0 just settles on the start heading
            if (done || timeout) { stepIndex++; startStep(pose); }
            return;
        }
        if (done || timeout) {
            results[stepIndex] = timeout
                    ? String.format(Locale.US, "TIMEOUT, error %+.1f°", err)
                    : String.format(Locale.US, "%.2f s, overshoot %.1f°", stepTimer.seconds(), Math.max(0, overshoot));
            if (stepIndex == STEPS_DEG.length - 1) {
                mode = Mode.MANUAL;                 // finished
            } else {
                stepIndex++;
                startStep(pose);
            }
        }
    }

    private static double get(int i) {
        switch (i) {
            case 0:  return HeadingPID.KP;
            case 1:  return HeadingPID.KI;
            case 2:  return HeadingPID.KD;
            case 3:  return HeadingPID.KS;
            case 4:  return HeadingPID.MAX_TURN;
            default: return HeadingPID.KS_FADE_DEG;
        }
    }

    private static void change(int i, double delta) {
        double v = Math.max(0, get(i) + delta);
        switch (i) {
            case 0:  HeadingPID.KP = v; break;
            case 1:  HeadingPID.KI = v; break;
            case 2:  HeadingPID.KD = v; break;
            case 3:  HeadingPID.KS = v; break;
            case 4:  HeadingPID.MAX_TURN = Math.min(1, v); break;
            default: HeadingPID.KS_FADE_DEG = v; break;
        }
    }

    private static double norm(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }
}
