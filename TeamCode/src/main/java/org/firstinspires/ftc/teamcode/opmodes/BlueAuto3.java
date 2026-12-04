package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.Graphs;

import org.firstinspires.ftc.teamcode.subsystems.Hubs;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Field;
import org.firstinspires.ftc.teamcode.subsystems.HeadingPID;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * BLUE AUTO 3
 *
 *   1  shoot preload
 *   2  path 1
 *   3  intake on
 *   4  path 2 into the corner (135, 134) at half speed
 *   5  path 2b: back out to (124, 124) (intake still on)
 *   6  path 2c: back into the corner (135, 134) at half speed (intake still on)
 *   7  path 2d: drive to the shooting spot (120, 120) (intake still on)
 *   8  intake off, shoot
 *   9  path 3: park (full speed)
 *  10  stop everything
 *
 * Every path except the last has a time limit: if the robot can't reach the end
 * (e.g. balls jammed in the corner), it moves on to the next step anyway.
 *
 * Every "shoot" step: the robot turns in place to face the hive cell (HeadingPID),
 * then shoots.
 *
 * Same route as RED AUTO 3, rotated 180° around the field center
 * (x -> 144 - x, y -> 144 - y, heading -> heading + 180°). Edit freely.
 *
 * The final pose + alliance go to the blackboard for TeleOp.
 * Needs a tuned Foresight config (Constants.create throws until then).
 */
@Autonomous(name = "BLUE AUTO 3", group = "Competition", preselectTeleOp = "TeleOp")
public class BlueAuto3 extends OpMode {

    private static final boolean IS_RED = false;

    public static double SLOW_SPEED = 0.5;   // paths 2 and 2c (fraction of full speed)

    // Time limits (seconds): after this the path is abandoned and the next step starts.
    public static double PATH_1_TIMEOUT  = 3.0;
    public static double PATH_2_TIMEOUT  = 2.0;
    public static double PATH_2B_TIMEOUT = 1.5;
    public static double PATH_2C_TIMEOUT = 2.0;
    public static double PATH_2D_TIMEOUT = 2.0;

    // ── Poses (inches, degrees) ──────────────────────────────────────────────
    private static final Pose START = new Pose(88.088, 135.713, Math.toRadians(-90));

    private Path path1() {
        return curve(new Pose(88.088, 135.713), new Pose(107.323, 127.461), new Pose(127.538, 132.317))
                .linear(Math.toRadians(-90), Math.toRadians(80));
    }

    private Path path2() {      // into the corner, intaking
        return line(new Pose(127.538, 132.317), new Pose(135, 134))
                .constant(Math.toRadians(80))
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED));
    }

    private Path path2b() {     // back out a little
        return line(new Pose(135, 134), new Pose(124, 124))
                .constant(Math.toRadians(80));
    }

    private Path path2c() {     // back into the corner, intaking again
        return line(new Pose(124, 124), new Pose(135, 134))
                .constant(Math.toRadians(80))
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED));
    }

    private Path path2d() {     // to the shooting spot
        return line(new Pose(135, 134), new Pose(120, 120))
                .constant(Math.toRadians(80));
    }

    private Path path3() {      // park
        return curve(new Pose(120, 120), new Pose(115.644, 82.226), new Pose(130.917, 50.405))
                .reverseTangent();
    }

    // ── Sequence ─────────────────────────────────────────────────────────────
    private enum Step {
        SHOOT_PRELOAD, WAIT_SHOT_1,
        PATH_1,
        PATH_2,
        PATH_2B,
        PATH_2C,
        PATH_2D,
        WAIT_SHOT_2,
        PATH_3,
        DONE
    }

    private Follower follower;
    private Shooter shooter;
    private final HeadingPID headingPID = new HeadingPID();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private Step step = Step.SHOOT_PRELOAD;
    private String timeouts = "none";

    @Override
    public void init() {
        Hubs.bulkCachingAuto(hardwareMap);   // faster loops
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        follower.update();

        shooter = new Shooter(hardwareMap);
        shooter.setAlliance(IS_RED);

        telemetry.addLine("BLUE AUTO 3");
        telemetry.addData("Start", "x %.1f  y %.1f  h %.0f°", START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        go(Step.SHOOT_PRELOAD);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();
        if (step != Step.DONE) shooter.update(pose); // after the last step everything stays off

        // Shooting: turn the robot in place to face the hive cell, then the shot fires.
        if (step != Step.DONE && shooter.isBusy()) {
            double turn = headingPID.calculate(pose.heading(), shooter.aimHeading(), follower.velocity().omega);
            follower.manual(new DrivePowers(0, 0, turn));
            shooter.setAimReady(headingPID.atTarget());
        } else {
            headingPID.reset();
        }

        boolean shotDone = !shooter.isBusy();

        switch (step) {
            case SHOOT_PRELOAD:                                       // 1
                shooter.shoot();
                go(Step.WAIT_SHOT_1);
                break;
            case WAIT_SHOT_1:
                if (shotDone) { follower.follow(path1()); go(Step.PATH_1); }    // 2
                break;
            case PATH_1:
                if (pathFinished(PATH_1_TIMEOUT)) {
                    shooter.setIntake(1);                             // 3
                    follower.follow(path2());                         // 4 (half speed)
                    go(Step.PATH_2);
                }
                break;
            case PATH_2:
                if (pathFinished(PATH_2_TIMEOUT)) {
                    follower.follow(path2b());                        // 5 (intake still on)
                    go(Step.PATH_2B);
                }
                break;
            case PATH_2B:
                if (pathFinished(PATH_2B_TIMEOUT)) {
                    follower.follow(path2c());                        // 6 (half speed, intake on)
                    go(Step.PATH_2C);
                }
                break;
            case PATH_2C:
                if (pathFinished(PATH_2C_TIMEOUT)) {
                    follower.follow(path2d());                        // 7 (intake still on)
                    go(Step.PATH_2D);
                }
                break;
            case PATH_2D:
                if (pathFinished(PATH_2D_TIMEOUT)) {
                    shooter.setIntake(0);
                    shooter.shoot();                                  // 8
                    go(Step.WAIT_SHOT_2);
                }
                break;
            case WAIT_SHOT_2:
                if (shotDone) { follower.follow(path3()); go(Step.PATH_3); }    // 9 park (full speed)
                break;
            case PATH_3:                                              // last path: no time limit
                if (!follower.isBusy()) {
                    follower.stop();                                  // 10
                    shooter.stop();
                    go(Step.DONE);
                }
                break;
            case DONE:
                break;
        }

        // Keep the blackboard current, so TeleOp gets a pose even if Auto is cut off.
        Field.savePose(blackboard, pose, IS_RED);

        telemetry.addLine("BLUE AUTO 3");
        telemetry.addData("Step", "%s  (%.1f s)", step, stepTimer.seconds());
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Timed out", timeouts);
        telemetry.addData("Robot", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower", "%s  %.0f%%", follower.mode(), follower.completion() * 100);
        shooter.addTelemetry(telemetry);
        telemetry.update();
        Graphs.send();
    }

    @Override
    public void stop() {
        if (follower != null) Field.savePose(blackboard, follower.pose(), IS_RED);
        if (shooter != null) shooter.stop();
    }

    /** True when the current path is done, or has taken longer than its time limit. */
    private boolean pathFinished(double timeoutSec) {
        if (!follower.isBusy()) return true;
        if (stepTimer.seconds() > timeoutSec) {
            timeouts = timeouts.equals("none") ? step.toString() : timeouts + ", " + step;
            return true;
        }
        return false;
    }

    private void go(Step s) {
        step = s;
        stepTimer.reset();
    }
}
