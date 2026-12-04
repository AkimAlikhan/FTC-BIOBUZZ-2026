package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

/**
 * Numbers for the Panels Graph tab (http://192.168.43.1:8001 on the robot Wi-Fi).
 *
 *   Graphs.add("Flywheel actual", vel);   // any number, any time during the loop
 *   Graphs.send();                        // once at the end of every loop
 *
 * In Panels open "Graph" and tick the values you want to see over time.
 */
public final class Graphs {
    private static final TelemetryManager PANELS = PanelsTelemetry.INSTANCE.getTelemetry();

    private Graphs() {}

    public static void add(String name, double value) {
        PANELS.addData(name, value);
    }

    public static void send() {
        PANELS.update();
    }
}
