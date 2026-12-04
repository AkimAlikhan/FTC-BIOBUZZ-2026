package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Bulk caching: instead of one message to the hub for every motor/encoder read, the hub
 * sends all its motor data in ONE read per loop. Faster loops = the flywheel PIDF, ball
 * detection and heading PID all react faster.
 *
 * AUTO mode is the safe one: it refreshes the cache by itself whenever the same value is
 * read twice, so no code has to clear it. (I2C devices like the Pinpoint are not affected.)
 *
 * Call Hubs.bulkCachingAuto(hardwareMap) first thing in init().
 */
public final class Hubs {
    private Hubs() {}

    public static void bulkCachingAuto(HardwareMap hw) {
        for (LynxModule hub : hw.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
}
