package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Two servos on ONE shaft (one mounted mirrored), driven as one.
 * On this robot: the FLOWER ARM. LOW = arm DOWN (slam into the flower to intake),
 * HIGH = arm UP (stowed).
 *
 * Two servos are never identical: their spline teeth and endpoints differ a little, so the
 * same setPosition() number puts them at slightly different angles and they FIGHT (buzz,
 * heat up, strip). Instead, each servo gets its own calibrated range:
 *
 *   A_LOW / B_LOW    each servo's position when the shaft is at its LOW end
 *   A_HIGH / B_HIGH  each servo's position when the shaft is at its HIGH end
 *
 * set(p) with p = 0..1 puts the shaft at that fraction of the way from LOW to HIGH,
 * converting p separately for each servo. The mirrored servo simply has LOW > HIGH
 * (its range runs the other way), so no setDirection() is needed.
 *
 * Find the four numbers with "TUNE: Synced Servos" and paste them here.
 */
@Configurable   // live-tunable in Panels (http://192.168.43.1:8001)
public class SyncedServos {

    // Driver Hub config names of the two servos.
    public static String NAME_A = "flowerLeft";
    public static String NAME_B = "flowerRight";

    // Calibrated ranges (paste from "TUNE: Synced Servos").
    public static double A_LOW = 0.0, A_HIGH = 1.0;
    public static double B_LOW = 1.0, B_HIGH = 0.0;   // mirrored servo: runs the other way

    public final ServoImplEx a, b;
    private double p = 0;

    public SyncedServos(HardwareMap hw) {
        this(hw, NAME_A, NAME_B);
    }

    public SyncedServos(HardwareMap hw, String nameA, String nameB) {
        a = hw.get(ServoImplEx.class, nameA);
        b = hw.get(ServoImplEx.class, nameB);
    }

    /** Like the constructor, but returns null (instead of crashing) if a servo isn't in the config. */
    public static SyncedServos tryCreate(HardwareMap hw) {
        if (hw.tryGet(ServoImplEx.class, NAME_A) == null || hw.tryGet(ServoImplEx.class, NAME_B) == null) return null;
        return new SyncedServos(hw);
    }

    /** Move the shaft: 0 = LOW end, 1 = HIGH end. Both servos stay in sync. */
    public void set(double fraction) {
        p = Math.max(0, Math.min(1, fraction));
        a.setPosition(positionA(p));
        b.setPosition(positionB(p));
    }

    public double get() { return p; }

    public static double positionA(double p) { return A_LOW + p * (A_HIGH - A_LOW); }
    public static double positionB(double p) { return B_LOW + p * (B_HIGH - B_LOW); }

    /** Turn one servo's output on/off (off = it goes limp). Used while calibrating. */
    public void enableA(boolean on) { if (on) a.setPwmEnable(); else a.setPwmDisable(); }
    public void enableB(boolean on) { if (on) b.setPwmEnable(); else b.setPwmDisable(); }
}
