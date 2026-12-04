package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * The shooter's flywheel: ONE wheel driven by TWO motors (same power to both: they are
 * locked to the same wheel, so they always spin at the same speed and share the load).
 *
 * Speed = the HIGHER of the two encoder readings. If one encoder fails (reads 0 or far too
 * low), the other still gives the right speed. If the two disagree by more than
 * MISMATCH_WARN ticks/s while spinning, encoderWarning() says so: check that encoder's cable.
 *
 * Both motors MUST push the wheel the same way. Check with "TEST: Flywheel Motors":
 * run each motor alone, and set its direction so the wheel spins the SHOOTING way for both.
 * Then check that BOTH velocities read POSITIVE while shooting (each motor's direction
 * also sets its encoder's sign).
 */
@Configurable   // live-tunable in Panels (http://192.168.43.1:8001)
public class FlywheelMotors {

    public static String NAME_1 = "flywheel";
    public static String NAME_2 = "flywheel2";

    /** Warn when the two encoders disagree by more than this (ticks/s) while spinning. */
    public static double MISMATCH_WARN = 200;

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

    /** Flywheel speed in ticks/s (+ = shooting direction): the higher of the two encoders. */
    public double getVelocity() {
        return Math.max(velocity1(), velocity2());
    }

    public double velocity1() { return motor1.getVelocity(); }
    public double velocity2() { return motor2.getVelocity(); }

    /** null when the encoders agree; otherwise a short message saying which one looks wrong. */
    public String encoderWarning() {
        double v1 = velocity1(), v2 = velocity2();
        if (Math.max(v1, v2) < 300) return null;                 // not really spinning yet
        if (Math.abs(v1 - v2) <= MISMATCH_WARN) return null;
        return String.format(java.util.Locale.US, "encoders disagree: %s %.0f vs %s %.0f - check the lower one",
                NAME_1, v1, NAME_2, v2);
    }

    public void resetEncoder() {
        for (DcMotorEx m : new DcMotorEx[] { motor1, motor2 }) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }
}
