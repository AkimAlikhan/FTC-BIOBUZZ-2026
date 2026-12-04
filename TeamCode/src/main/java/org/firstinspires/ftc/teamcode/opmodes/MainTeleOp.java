package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.Graphs;

import org.firstinspires.ftc.teamcode.subsystems.Hubs;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Field;
import org.firstinspires.ftc.teamcode.subsystems.HeadingPID;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.SyncedServos;

/**
 * BIOBUZZ competition TeleOp.
 *
 * Uses the Pedro 3.0 Pinpoint localizer + Mecanum drivetrain directly, so it runs
 * BEFORE Foresight is tuned (no Follower needed for driving and aiming).
 *
 * INIT:  DPAD LEFT = RED,  DPAD RIGHT = BLUE  (defaults to the alliance the last Auto ran)
 *
 * GAMEPAD 1
 *   Left stick      drive (field-centric, from this alliance's driver station)
 *   Right stick X   turn
 *   Left bumper     SHOOT: the robot turns to face the hive cell (HeadingPID) while the
 *                   flywheel spins up -> gate opens -> 4 short feed pulses (flywheel recovers
 *                   between them) -> close gate, stop all
 *   Right trigger   intake in              Left trigger   intake out
 *   Right bumper    flower arm: toggle DOWN (intake from the flower) / UP
 *   Triangle / Y    reset pose: red (24, 24, 90°), blue mirrored (120, 120, -90°)
 *
 * While shooting, the heading PID controls turning (right stick is ignored); you can still
 * drive with the left stick. The shooter is fixed and shoots straight forward.
 * Shooter settings: subsystems/Shooter.java. Turning gains: subsystems/HeadingPID.java.
 */
@TeleOp(name = "TeleOp", group = "Competition")
public class MainTeleOp extends OpMode {

    // ── Start pose: the last pose saved on the blackboard (by Auto or a previous TeleOp).
    // If there is none, this one. Same for both alliances.
    public static double START_X = 111.639, START_Y = 10.719, START_HEADING_DEG = 90;   // = BLUE AUTO 2 start

    // ── Triangle reset pose, written for RED. Blue = mirrored through the field center
    // (x -> 144 - x, y -> 144 - y, heading + 180°), so blue resets to (120, 120, -90°).
    public static double RESET_X = 24, RESET_Y = 24, RESET_HEADING_DEG = 90;

    // ── Field-centric: the field direction each driver faces. Red drivers stand at the
    // left wall (look toward +x), blue drivers at the right wall (look toward -x).
    public static double RED_DRIVER_FORWARD_DEG  = 0;
    public static double BLUE_DRIVER_FORWARD_DEG = 180;

    protected Localizer localizer;
    protected Mecanum drivetrain;
    protected Shooter shooter;
    protected SyncedServos flowerArm;     // null if "flowerLeft"/"flowerRight" aren't configured
    private boolean flowerDown = false, lastRB = false;

    // Flower arm positions (0 = LOW end = DOWN, 1 = HIGH end = UP; calibrate with "TUNE: Synced Servos").
    public static double FLOWER_DOWN = 0, FLOWER_UP = 1;
    protected final HeadingPID headingPID = new HeadingPID();

    protected boolean isRed = true;
    private boolean lastTriangle = false;
    private Pose autoPose;

    // ── Hooks for the test / tuning TeleOps that extend this one ─────────────
    /** true = start from the pose (and alliance) the last Auto saved. */
    protected boolean useSavedPose() { return true; }
    /** true = save the pose at the end, for the next OpMode. */
    protected boolean savePoseOnStop() { return true; }
    /** Shown at the top of telemetry. */
    protected String title() { return "TeleOp"; }
    /** Called every loop before the shooter updates (extra controls). */
    protected void extraControls(Pose pose) {}
    /** Called every loop after the normal telemetry. */
    protected void extraTelemetry() {}

    @Override
    public void init() {
        Hubs.bulkCachingAuto(hardwareMap);   // faster loops
        localizer  = Constants.createLocalizer(hardwareMap);
        drivetrain = Constants.createDrivetrain(hardwareMap);

        // Pose + alliance from the last Auto/TeleOp, if any.
        autoPose = useSavedPose() ? Field.loadPose(blackboard) : null;
        isRed    = useSavedPose() ? Field.loadRed(blackboard, true) : true;
        shooter  = new Shooter(hardwareMap);
        flowerArm = SyncedServos.tryCreate(hardwareMap);   // doesn't move until START
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left)  isRed = true;
        if (gamepad1.dpad_right) isRed = false;
        telemetry.addLine(title());
        telemetry.addData("ALLIANCE", isRed ? "RED  (dpad ◄)" : "BLUE (dpad ►)");
        telemetry.addLine("DPAD ◄ = RED    DPAD ► = BLUE");
        if (autoPose != null) {
            telemetry.addData("Start from Auto pose", "x %.1f  y %.1f  h %.0f°",
                    autoPose.x(), autoPose.y(), Math.toDegrees(autoPose.heading()));
        } else {
            Pose s = startPose();
            telemetry.addData("Start pose", "x %.1f  y %.1f  h %.0f°", s.x(), s.y(), Math.toDegrees(s.heading()));
        }
        telemetry.update();
    }

    @Override
    public void start() {
        shooter.setAlliance(isRed);
        if (flowerArm != null) flowerArm.set(FLOWER_UP);
        localizer.setPose(autoPose != null ? autoPose : startPose());
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.pose();

        boolean triangle = gamepad1.triangle;
        if (triangle && !lastTriangle) localizer.setPose(resetPose());
        lastTriangle = triangle;

        // ── Shooter (computes the aim heading for this pose) ─────────────────
        shooter.setIntake(gamepad1.right_trigger - gamepad1.left_trigger);
        if (gamepad1.left_bumper) shooter.shoot();
        if (gamepad1.right_bumper && !lastRB) flowerDown = !flowerDown;
        lastRB = gamepad1.right_bumper;
        if (flowerArm != null) flowerArm.set(flowerDown ? FLOWER_DOWN : FLOWER_UP);
        extraControls(pose);
        shooter.update(pose);

        // ── Turning: heading PID while shooting, the driver otherwise ────────
        double turn;
        if (shooter.isBusy()) {
            turn = headingPID.calculate(pose.heading(), shooter.aimHeading(), localizer.velocity().omega);
            shooter.setAimReady(headingPID.atTarget());
        } else {
            headingPID.reset();
            turn = -gamepad1.right_stick_x * 0.7;   // Pedro: +turn = CCW
        }

        // ── Drive: always active, field-centric from this alliance's driver station ─
        double driverForward = Math.toRadians(isRed ? RED_DRIVER_FORWARD_DEG : BLUE_DRIVER_FORWARD_DEG);
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,          // Pedro: +strafe = left
                turn,
                pose.heading() - driverForward);
        drivetrain.drive(powers, true);

        telemetry.addLine(title());
        telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
        telemetry.addData("Robot", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        shooter.addTelemetry(telemetry);
        telemetry.addData("Flower arm", flowerArm == null ? "not configured" : (flowerDown ? "DOWN (R1)" : "UP (R1)"));
        if (shooter.isBusy()) telemetry.addData("Heading error", "%.1f°", headingPID.errorDeg());
        Graphs.add("Heading error", shooter.isBusy() ? headingPID.errorDeg() : 0);
        extraTelemetry();
        telemetry.update();
        Graphs.send();
    }

    @Override
    public void stop() {
        if (localizer != null && savePoseOnStop()) Field.savePose(blackboard, localizer.pose(), isRed);
        if (drivetrain != null) drivetrain.stop();
        if (shooter != null) shooter.stop();
    }

    /** Triangle reset: RESET_X/Y/HEADING for red, mirrored through the field center for blue. */
    protected Pose resetPose() {
        return Field.pose(isRed, RESET_X, RESET_Y, RESET_HEADING_DEG);
    }

    protected Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }
}
