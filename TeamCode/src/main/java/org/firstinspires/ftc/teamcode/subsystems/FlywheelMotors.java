package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The shooter's flywheel: ONE wheel driven by TWO motors.
 *
 *   FLYWHEEL_1  has the encoder: its speed is what the PIDF controls
 *   FLYWHEEL_2  no encoder: always gets the same power as motor 1
 *
 * Both motors MUST push the wheel the same way. Check with "TEST: Flywheel Motors":
 * run each motor alone, and set its direction so the wheel spins the SHOOTING way for both.
 * Then check that motor 1's velocity reads POSITIVE while shooting (motor 1's direction
 * also sets the encoder's sign).
 */
@Configurable   // live-tunable in Panels (http://192.168.43.1:8001)
public class FlywheelMotors {

    public static String NAME_1 = "flywheel";    // with encoder
    public static String NAME_2 = "flywheel2";   // no encoder

    public static DcMotorSimple.Direction DIR_1 = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction DIR_2 = DcMotorSimple.Direction.FORWARD;   // TODO check

    public final DcMotorEx motor1, motor2;

    public FlywheelMotors(HardwareMap hw) {
        motor1 = hw.get(DcMotorEx.class, NAME_1);
        motor2 = hw.get(DcMotorEx.class, NAME_2);
        motor1.setDirection(DIR_1);
        motor2.setDirection(DIR_2);
        for (DcMotorEx m : new DcMotorEx[] { motor1, motor2 }) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);       // encoder still counts
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }
    }

    /** Same power to both motors. */
    public void setPower(double power) {
        motor1.setPower(power);
        motor2.setPower(power);
    }

    /** Flywheel speed in ticks/s, from motor 1's encoder (+ = shooting direction). */
    public double getVelocity() {
        return motor1.getVelocity();
    }

    public void resetEncoder() {
        motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
