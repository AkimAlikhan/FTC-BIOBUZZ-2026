package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.Graphs;

import org.firstinspires.ftc.teamcode.subsystems.Hubs;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Field;

/**
 * AUTO-MLP-RED
 *
 *   1  start at (9, 84) facing 90°
 *   2  drive straight to (9, 110), heading along the path
 *   3  stop
 *
 * No shooting. The final pose goes to the blackboard for TeleOp (alliance = red).
 * Needs a tuned Foresight config.
 */
@Autonomous(name = "AUTO-MLP-RED", group = "Competition", preselectTeleOp = "TeleOp")
public class AutoMlpRed extends OpMode {

    private static final boolean IS_RED = true;

    private static final Pose START = new Pose(9, 84, Math.toRadians(90));

    private Path path() {
        return line(new Pose(9, 84), new Pose(9, 110)).tangent();
    }

    private enum Step { PATH, DONE }

    private Follower follower;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private Step step = Step.PATH;

    @Override
    public void init() {
        Hubs.bulkCachingAuto(hardwareMap);   // faster loops
        follower = Constants.create(hardwareMap);
        follower.setPose(START);
        follower.update();

        telemetry.addLine("AUTO-MLP-RED");
        telemetry.addData("Start", "x %.1f  y %.1f  h %.0f°", START.x(), START.y(), Math.toDegrees(START.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        follower.follow(path());
        step = Step.PATH;
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();

        if (step == Step.PATH && !follower.isBusy()) {
            follower.stop();
            step = Step.DONE;
        }

        // Keep the blackboard current, so TeleOp gets a pose even if Auto is cut off.
        Field.savePose(blackboard, pose, IS_RED);

        telemetry.addLine("AUTO-MLP-RED");
        telemetry.addData("Step", step);
        telemetry.addData("Time", "%.1f s", matchTimer.seconds());
        telemetry.addData("Robot", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower", "%s  %.0f%%", follower.mode(), follower.completion() * 100);
        telemetry.update();
        Graphs.send();
    }

    @Override
    public void stop() {
        if (follower != null) {
            Field.savePose(blackboard, follower.pose(), IS_RED);
            follower.stop();
        }
    }
}
