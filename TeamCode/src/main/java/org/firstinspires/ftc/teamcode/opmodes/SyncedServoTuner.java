package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.SyncedServos;

import java.util.Locale;

/**
 * Calibrate two servos that share one shaft, so they move in sync without fighting.
 *
 * Steps (DPAD LEFT / RIGHT to switch):
 *   1  A LOW    only servo A powered (B is limp): move the shaft to its LOW end
 *   2  A HIGH   only servo A powered: move the shaft to its HIGH end
 *   3  B LOW    only servo B powered (A is limp): move the shaft to the SAME low end
 *   4  B HIGH   only servo B powered: move the shaft to the SAME high end
 *   5  TEST     both powered, in sync: sweep the shaft and listen for buzzing
 *
 *   DPAD UP / DOWN   +/- 0.01 (fine)      RB / LB   +/- 0.05 (coarse)
 *   In TEST: DPAD UP / DOWN = shaft +/- 0.05, Cross = go to 0 (LOW), Triangle = go to 1 (HIGH)
 *
 * Use a mark on the shaft (or a fixed stop) so steps 3-4 hit exactly the same spots as 1-2.
 * If both servos buzz in TEST at an end, nudge that servo's value until the buzz stops.
 * Copy the printed line into subsystems/SyncedServos.java.
 */
@TeleOp(name = "TUNE: Synced Servos", group = "Tuning")
public class SyncedServoTuner extends OpMode {

    private static final String[] STEPS = { "A LOW", "A HIGH", "B LOW", "B HIGH", "TEST (both)" };

    private SyncedServos servos;
    private final double[] values = new double[4];   // A_LOW, A_HIGH, B_LOW, B_HIGH
    private int step = 0;
    private double testPos = 0;
    private boolean started = false;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastRB, lastLB, lastCross, lastTriangle;

    @Override
    public void init() {
        servos = new SyncedServos(hardwareMap);
        values[0] = SyncedServos.A_LOW;
        values[1] = SyncedServos.A_HIGH;
        values[2] = SyncedServos.B_LOW;
        values[3] = SyncedServos.B_HIGH;
        // Both limp until PLAY, so nothing moves or fights during INIT.
        servos.enableA(false);
        servos.enableB(false);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("TUNE: Synced Servos");
        telemetry.addData("Servos", "A = \"%s\", B = \"%s\"", SyncedServos.NAME_A, SyncedServos.NAME_B);
        telemetry.addLine("Both are limp now. Press PLAY to start with step 1 (A LOW).");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpad_right && !lastRight) step = (step + 1) % STEPS.length;
        if (gamepad1.dpad_left && !lastLeft)   step = (step + STEPS.length - 1) % STEPS.length;

        if (step < 4) {
            double d = 0;
            if (gamepad1.dpad_up && !lastUp)     d += 0.01;
            if (gamepad1.dpad_down && !lastDown) d -= 0.01;
            if (gamepad1.right_bumper && !lastRB) d += 0.05;
            if (gamepad1.left_bumper && !lastLB)  d -= 0.05;
            values[step] = clip(values[step] + d);
        } else {
            if (gamepad1.dpad_up && !lastUp)     testPos = clip(testPos + 0.05);
            if (gamepad1.dpad_down && !lastDown) testPos = clip(testPos - 0.05);
            if (gamepad1.cross && !lastCross)       testPos = 0;
            if (gamepad1.triangle && !lastTriangle) testPos = 1;
        }

        lastUp = gamepad1.dpad_up; lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left; lastRight = gamepad1.dpad_right;
        lastRB = gamepad1.right_bumper; lastLB = gamepad1.left_bumper;
        lastCross = gamepad1.cross; lastTriangle = gamepad1.triangle;

        // Apply: only the servo being calibrated is powered; in TEST both, in sync.
        SyncedServos.A_LOW = values[0];  SyncedServos.A_HIGH = values[1];
        SyncedServos.B_LOW = values[2];  SyncedServos.B_HIGH = values[3];
        boolean aOn = step <= 1 || step == 4;
        boolean bOn = (step == 2 || step == 3) || step == 4;
        servos.enableA(aOn);
        servos.enableB(bOn);
        if (step < 4) {
            if (aOn) servos.a.setPosition(values[step]);
            if (bOn) servos.b.setPosition(values[step]);
        } else {
            servos.set(testPos);
        }
        started = true;

        telemetry.addData("Step", "%d of 5: %s", step + 1, STEPS[step]);
        telemetry.addData("Powered", "%s%s", aOn ? "A " : "", bOn ? "B" : "");
        for (int i = 0; i < 4; i++) {
            telemetry.addData((i == step ? ">> " : "   ") + STEPS[i], "%.3f", values[i]);
        }
        if (step == 4) {
            telemetry.addData("Shaft", "%.2f  ->  A %.3f   B %.3f", testPos,
                    SyncedServos.positionA(testPos), SyncedServos.positionB(testPos));
            telemetry.addLine("Buzzing at an end = those two values disagree: go back and nudge one.");
        }
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US,
                "A_LOW = %.3f, A_HIGH = %.3f;  B_LOW = %.3f, B_HIGH = %.3f;",
                values[0], values[1], values[2], values[3]));
        telemetry.addLine("DPAD L/R step | DPAD U/D ±0.01 | RB/LB ±0.05 | TEST: ✕ = 0, △ = 1");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (started) {
            servos.enableA(false);
            servos.enableB(false);
        }
    }

    private static double clip(double v) {
        return Math.max(0, Math.min(1, v));
    }
}
