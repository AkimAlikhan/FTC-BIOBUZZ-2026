package org.firstinspires.ftc.teamcode.opmodes;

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
import org.firstinspires.ftc.teamcode.subsystems.Graphs;
import org.firstinspires.ftc.teamcode.subsystems.HeadingPID;
import org.firstinspires.ftc.teamcode.subsystems.Hubs;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.SyncedServos;

/**
 * BLUE AUTO 3
 *
 *   1  shoot preload
 *   2  path 1
 *   3  intake on, path 2 at half speed
 *   4  path 3 at full speed (intake still on)
 *   5  shoot
 *   6  flower arm DOWN + intake on, path 4 at half speed
 *   7  wait 1.5 s under the flower (arm down, intake on)
 *   8  path 5 at full speed
 *   9  shoot
 *  10  intake off, path 6
 *  11  intake on, path 7 at half speed
 *  12  path 8 at full speed, then path 9
 *  13  shoot
 *  14  intake off, flower arm UP, path 10
 *  15  stop everything
 *
 * The flower arm goes UP at START and stays down from step 6 to step 14.
 *
 * Every path except the last has a time limit: if the robot can't reach the end
 * (e.g. stuck on balls), it moves on to the next step anyway.
 *
 * Every "shoot" step: the robot turns in place to face the hive cell (HeadingPID),
 * then shoots. A shot turns the intake off when it ends.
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

    public static double SLOW_SPEED = 0.5;        // paths 2, 4 and 7 (fraction of full speed)
    public static double FLOWER_WAIT_SEC = 1.5;   // step 7

    // Time limits (seconds): after this the path is abandoned and the next step starts.
    public static double PATH_1_TIMEOUT = 3.0;
    public static double PATH_2_TIMEOUT = 2.0;
    public static double PATH_3_TIMEOUT = 4.0;
    public static double PATH_4_TIMEOUT = 2.0;
    public static double PATH_5_TIMEOUT = 1.5;
    public static double PATH_6_TIMEOUT = 3.5;
    public static double PATH_7_TIMEOUT = 2.0;
    public static double PATH_8_TIMEOUT = 1.5;
    public static double PATH_9_TIMEOUT = 3.5;

    // ── Poses (inches, degrees) ──────────────────────────────────────────────
    private static final Pose START = new Pose(88.088, 135.713, Math.toRadians(-90));

    private Path path1() {
        return curve(new Pose(88.088, 135.713), new Pose(107.323, 127.461), new Pose(127.538, 132.317))
                .linear(Math.toRadians(-90), Math.toRadians(80));
    }

    private Path path2() {      // half speed, intaking
        return line(new Pose(127.538, 132.317), new Pose(135.633, 134.942))
                .constant(Math.toRadians(80))
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED));
    }

    private Path path3() {      // up the field, backwards, to shoot
        return line(new Pose(135.633, 134.942), new Pose(97.907, 27.459))
                .reverseTangent();
    }

    private Path path4() {      // half speed, under the flower
        return line(new Pose(97.907, 27.459), new Pose(98.048, 14.793))
                .constant(Math.toRadians(-90))
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED));
    }

    private Path path5() {      // back out, to shoot
        return line(new Pose(98.048, 14.793), new Pose(98.072, 25.395))
                .reverseTangent();
    }

    private Path path6() {
        return line(new Pose(98.072, 25.395), new Pose(124.531, 96.462))
                .tangent();
    }

    private Path path7() {      // half speed, intaking
        return line(new Pose(124.531, 96.462), new Pose(132.075, 96.641))
                .tangent()
                .with(Constants.foresightConfig.maxPathSpeed.at(SLOW_SPEED));
    }

    private Path path8() {      // back out
        return line(new Pose(132.075, 96.641), new Pose(124.554, 96.3))
                .reverseTangent();
    }

    private Path path9() {      // up the field, backwards, to shoot
        return line(new Pose(124.554, 96.3), new Pose(98.36, 27.732))
                .reverseTangent();
    }

    private Path path10() {     // park
        return line(new Pose(98.36, 27.732), new Pose(131.286, 47.839))
                .tangent();
    }

    // ── Sequence ─────────────────────────────────────────────────────────────
    private enum Step {
        SHOOT_PRELOAD, WAIT_SHOT_1,
        PATH_1, PATH_2, PATH_3, WAIT_SHOT_2,
        PATH_4, WAIT_FLOWER, PATH_5, WAIT_SHOT_3,
        PATH_6, PATH_7, PATH_8, PATH_9, WAIT_SHOT_4,
        PATH_10,
        DONE
    }

    private Follower follower;
    private Shooter shooter;
    private SyncedServos flowerArm;          // null if "flowerLeft"/"flowerRight" aren't configured
    private boolean flowerIsUp = true;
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
        flowerArm = SyncedServos.tryCreate(hardwareMap);   // doesn't move until START

        telemetry.addLine("BLUE AUTO 3");
        telemetry.addData("Start", "x %.1f  y %.1f  h %.0f°", START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.addData("Flower arm", flowerArm == null ? "NOT CONFIGURED (steps 6-14 run without it)" : "found");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        flowerUp(true);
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
                    follower.follow(path2());                         //   half speed
                    go(Step.PATH_2);
                }
                break;
            case PATH_2:
                if (pathFinished(PATH_2_TIMEOUT)) {
                    follower.follow(path3());                         // 4 full speed, intake still on
                    go(Step.PATH_3);
                }
                break;
            case PATH_3:
                if (pathFinished(PATH_3_TIMEOUT)) {
                    shooter.setIntake(0);
                    shooter.shoot();                                  // 5
                    go(Step.WAIT_SHOT_2);
                }
                break;
            case WAIT_SHOT_2:
                if (shotDone) {
                    flowerUp(false);                                  // 6 arm down
                    shooter.setIntake(1);                             //   intake on
                    follower.follow(path4());                         //   half speed
                    go(Step.PATH_4);
                }
                break;
            case PATH_4:
                if (pathFinished(PATH_4_TIMEOUT)) go(Step.WAIT_FLOWER);           // 7
                break;
            case WAIT_FLOWER:                                         // arm down, intake on
                if (stepTimer.seconds() > FLOWER_WAIT_SEC) {
                    follower.follow(path5());                         // 8 full speed
                    go(Step.PATH_5);
                }
                break;
            case PATH_5:
                if (pathFinished(PATH_5_TIMEOUT)) {
                    shooter.setIntake(0);
                    shooter.shoot();                                  // 9
                    go(Step.WAIT_SHOT_3);
                }
                break;
            case WAIT_SHOT_3:
                if (shotDone) {
                    shooter.setIntake(0);                             // 10 intake off
                    follower.follow(path6());
                    go(Step.PATH_6);
                }
                break;
            case PATH_6:
                if (pathFinished(PATH_6_TIMEOUT)) {
                    shooter.setIntake(1);                             // 11 intake on
                    follower.follow(path7());                         //    half speed
                    go(Step.PATH_7);
                }
                break;
            case PATH_7:
                if (pathFinished(PATH_7_TIMEOUT)) {
                    follower.follow(path8());                         // 12 full speed
                    go(Step.PATH_8);
                }
                break;
            case PATH_8:
                if (pathFinished(PATH_8_TIMEOUT)) {
                    follower.follow(path9());
                    go(Step.PATH_9);
                }
                break;
            case PATH_9:
                if (pathFinished(PATH_9_TIMEOUT)) {
                    shooter.setIntake(0);
                    shooter.shoot();                                  // 13
                    go(Step.WAIT_SHOT_4);
                }
                break;
            case WAIT_SHOT_4:
                if (shotDone) {
                    shooter.setIntake(0);                             // 14 intake off
                    flowerUp(true);                                   //    arm up
                    follower.follow(path10());
                    go(Step.PATH_10);
                }
                break;
            case PATH_10:                                             // last path: no time limit
                if (!follower.isBusy()) {
                    follower.stop();                                  // 15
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
        telemetry.addData("Flower arm", flowerArm == null ? "not configured" : (flowerIsUp ? "UP" : "DOWN"));
        shooter.addTelemetry(telemetry);
        telemetry.update();
        Graphs.send();
    }

    @Override
    public void stop() {
        if (follower != null) Field.savePose(blackboard, follower.pose(), IS_RED);
        if (shooter != null) shooter.stop();
    }

    /** Flower arm up (HIGH) or down (LOW). Uses the same positions as TeleOp. */
    private void flowerUp(boolean up) {
        flowerIsUp = up;
        if (flowerArm != null) flowerArm.set(up ? MainTeleOp.FLOWER_UP : MainTeleOp.FLOWER_DOWN);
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
