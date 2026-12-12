package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.biobuzz.HuskyLensHiveTracker.RedHiveCellTarget;

/**
 * BumbleBotSimpleAuto
 * ===================
 * Read this 46-line OpMode right after {@link BumbleBotTeleop} before opening the full 2-Tip Auto!
 * Each {@code driver.*} call sets virtual {@link VirtualGamepad} sticks/buttons and steps the
 * exact same 50 Hz Simulink controller ({@link BumbleBotSimulinkTeleop}) used in TeleOp (23 AUTO pts):
 *   1. Drive 22 in. off the Red wall in Tile A2 (+3 LEAVE) and turn toward Red Audience CELL (C3).
 *   2. Lock HuskyLens onto Tags 34-37 (Learned IDs 1..4) and fire 4 preloads (+20 HIVE Tip #1).
 *   3. Wait 0.70 s for the HIVE damper to settle, then shut down cleanly inside try/finally (G403).
 */
@Autonomous(name = "BumbleBot: 1-Tip Starter (Start Here!)", group = "BIOBUZZ Example")
public class BumbleBotSimpleAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        BumbleBotAutoDriver driver = new BumbleBotAutoDriver(this);
        driver.init();
        driver.waitForStartWithLiveTelemetry(RedHiveCellTarget.RED_AUDIENCE_CELL);

        try {
            // Step 1: Leave West perimeter wall (Tile A2 -> Tile B2) while keeping shooter spun up
            driver.driveToOffset("1: LEAVE Wall -> B2", 22.0, 0.0, 0.0, 0.65,
                    false, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 2.2);
            driver.turnToHeading("1B: Face C3 CELL", 42.0, 0.55,
                    HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 1.2);

            // Step 2: Aim & set power from HuskyLens tag width, then launch 4 pre-loaded POLLEN
            driver.alignWithHuskyLensAndShoot("2: Aim & Fire 4 Preloads (Tip #1)",
                    RedHiveCellTarget.RED_AUDIENCE_CELL, 4, 2.0, 3.2);

            // Step 3: Allow HIVE Tip #1 to settle onto its damper (Section 10.5.1)
            driver.holdMotionless("3: Damper Settle", 0.70);
        } finally {
            driver.shutdownSafely();
        }

        while (opModeIsActive()) {
            sleep(20); // Stay completely motionless until 30.0s buzzer (Rule G403)
        }
    }
}
