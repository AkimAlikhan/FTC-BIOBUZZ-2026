package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Turns the whole robot to a field heading. Used by TeleOp, the LUT Finder and every Auto
 * to face the hive before shooting. Tune with "TUNE: Heading PID".
 *
 *   turn = kP * error + kI * integral(error) - kD * turnRate + kS * sign(error)
 *
 *   error     target heading - robot heading, shortest way, in DEGREES
 *   turnRate  how fast the robot is turning (deg/s, from odometry); damps overshoot
 *   kS        minimum turn power to overcome friction, so it always gets there.
 *             It fades out over the last KS_FADE_DEG (full kS farther away, 0 at the
 *             tolerance), so it can't rock the robot back and forth at the target.
 *   turn      Pedro convention: + = counter-clockwise, clipped to +/- MAX_TURN
 *
 * atTarget() is true once the robot has been within TOLERANCE_DEG, turning slower than
 * SETTLED_RATE_DEG, for SETTLE_SEC.
 */
@Configurable   // live-tunable in Panels (http://192.168.43.1:8001)
public class HeadingPID {
    public static double KP = 0.025;
    public static double KI = 0.0;
    public static double KD = 0.004;
    public static double KS = 0.12;
    public static double MAX_TURN = 0.8;

    public static double KS_FADE_DEG      = 6;    // kS shrinks to 0 over the last this many degrees
    public static double TOLERANCE_DEG     = 1.5;  // close enough
    public static double SETTLED_RATE_DEG  = 15;   // deg/s, "not turning anymore"
    public static double SETTLE_SEC        = 0.15; // must stay close this long
    public static double I_ZONE_DEG        = 8;    // integral only builds up this close

    private double integral = 0;
    private double lastErrorDeg = 0;
    private boolean inside = false;
    private final ElapsedTime dtTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private boolean first = true;

    /**
     * @param headingRad       robot heading (rad)
     * @param targetRad        heading to turn to (rad)
     * @param turnRateRadPerSec robot turn speed from odometry (rad/s)
     * @return turn power, + = counter-clockwise
     */
    public double calculate(double headingRad, double targetRad, double turnRateRadPerSec) {
        double dt = first ? 0 : Math.min(dtTimer.seconds(), 0.1);
        dtTimer.reset();
        first = false;

        double errorDeg = Math.toDegrees(wrap(targetRad - headingRad));
        double rateDeg = Math.toDegrees(turnRateRadPerSec);
        lastErrorDeg = errorDeg;

        boolean close = Math.abs(errorDeg) < TOLERANCE_DEG && Math.abs(rateDeg) < SETTLED_RATE_DEG;
        if (close && !inside) settleTimer.reset();
        inside = close;

        if (Math.abs(errorDeg) < I_ZONE_DEG) integral += errorDeg * dt;
        else integral = 0;

        if (Math.abs(errorDeg) < TOLERANCE_DEG) return 0;

        double absErr = Math.abs(errorDeg);
        double ksScale = KS_FADE_DEG <= TOLERANCE_DEG ? 1
                : Math.max(0, Math.min(1, (absErr - TOLERANCE_DEG) / (KS_FADE_DEG - TOLERANCE_DEG)));
        double turn = KP * errorDeg + KI * integral - KD * rateDeg + Math.signum(errorDeg) * KS * ksScale;
        return Math.max(-MAX_TURN, Math.min(MAX_TURN, turn));
    }

    /** True once the robot has settled on the target heading. */
    public boolean atTarget() {
        return inside && settleTimer.seconds() >= SETTLE_SEC;
    }

    /** Last error in degrees (+ = target is counter-clockwise from the robot). */
    public double errorDeg() { return lastErrorDeg; }

    public void reset() {
        integral = 0;
        inside = false;
        first = true;
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }
}
