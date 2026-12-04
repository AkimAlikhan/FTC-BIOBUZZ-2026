package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.FlywheelMotors;
import org.firstinspires.ftc.teamcode.subsystems.Graphs;
import org.firstinspires.ftc.teamcode.subsystems.Hubs;

/**
 * Set up the 2-motor flywheel: directions + encoder. Nothing else moves.
 *
 *   Square (□) HOLD   only motor 1 ("flywheel") at 30% power
 *   Circle (○) HOLD   only motor 2 ("flywheel2") at 30% power
 *   Right trigger     BOTH motors together (power = trigger)
 *
 * 1. Hold □: does the wheel spin the SHOOTING way? If not, flip FlywheelMotors.DIR_1.
 * 2. Hold ○: same check for motor 2. If not, flip FlywheelMotors.DIR_2.
 *    (Both must push the same way, or they fight each other.)
 * 3. Hold the trigger: BOTH encoder speeds must be POSITIVE and about the same. If one reads
 *    0, that encoder cable is unplugged or on the wrong port. The flywheel uses the higher one.
 *    Write down the speed at full trigger (top speed).
 *
 * Directions can be flipped live in Panels (FlywheelMotors), then copy them into the code.
 */
@TeleOp(name = "TEST: Flywheel Motors", group = "Test")
public class FlywheelEncoderTest extends OpMode {
    public static double SINGLE_POWER = 0.3;

    private FlywheelMotors flywheel;

    @Override
    public void init() {
        Hubs.bulkCachingAuto(hardwareMap);   // faster loops
        flywheel = new FlywheelMotors(hardwareMap);
        flywheel.resetEncoder();
    }

    @Override
    public void loop() {
        // Re-apply directions every loop, so a flip made in Panels shows immediately.
        flywheel.motor1.setDirection(FlywheelMotors.DIR_1);
        flywheel.motor2.setDirection(FlywheelMotors.DIR_2);

        String running;
        if (gamepad1.square) {
            flywheel.motor1.setPower(SINGLE_POWER);
            flywheel.motor2.setPower(0);
            running = "motor 1 only (" + FlywheelMotors.NAME_1 + ")";
        } else if (gamepad1.circle) {
            flywheel.motor1.setPower(0);
            flywheel.motor2.setPower(SINGLE_POWER);
            running = "motor 2 only (" + FlywheelMotors.NAME_2 + ")";
        } else {
            flywheel.setPower(gamepad1.right_trigger);
            running = gamepad1.right_trigger > 0.05 ? "both" : "none";
        }

        double vel = flywheel.getVelocity();
        telemetry.addData("Running", running);
        telemetry.addData("Velocity (ticks/s)", "%.0f   (higher of the two, must be + when shooting)", vel);
        telemetry.addData("Encoder 1 / 2", "%.0f / %.0f   (%s / %s)", flywheel.velocity1(), flywheel.velocity2(),
                FlywheelMotors.NAME_1, FlywheelMotors.NAME_2);
        String warn = flywheel.encoderWarning();
        telemetry.addData("Encoders", warn == null ? "OK" : "⚠ " + warn);
        telemetry.addData("Directions", "DIR_1 = %s   DIR_2 = %s", FlywheelMotors.DIR_1, FlywheelMotors.DIR_2);
        telemetry.addLine();
        telemetry.addLine("□ hold = motor 1 alone | ○ hold = motor 2 alone | R2 = both");
        telemetry.addLine("Each alone must spin the wheel the SHOOTING way.");
        telemetry.update();
        Graphs.add("Flywheel velocity", vel);
        Graphs.add("Flywheel enc 1", flywheel.velocity1());
        Graphs.add("Flywheel enc 2", flywheel.velocity2());
        Graphs.send();
    }

    @Override
    public void stop() {
        flywheel.setPower(0);
    }
}
