package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.biobuzz.HuskyLensHiveTracker.RedHiveCellTarget;

/**
 * BumbleBotRedTwoTipAuto
 * ======================
 * Full Red Alliance 2-Tip + Loading Zone Park Autonomous (48 AUTO points) built on
 * {@link BumbleBotAutoDriver}, {@link BumbleBotSimulinkTeleop}, and {@link HuskyLensHiveTracker}.
 *
 * FIELD COORDINATE COMPASS (Origin = SW Red Audience Corner, 24" per Tile):
 * -------------------------------------------------------------------------
 *   0 deg = East (+X, toward Blue)   |  +90 deg = North (+Y, away from Audience)
 *  -90 deg = South (-Y, Audience)    | +/-180 deg = West (-X, Red Alliance wall)
 *
 *        North / Far Perimeter Wall (Y = 144")
 *     +--------+--------+--------+--- ... (Blue Side Columns D, E, F)
 *   6 |   A6   |   B6  [FLOWER]  |  <- B6/C6 North FLOWER (48",144"): 4 POLLEN at bottom
 *     +--------+--------+--------+
 *   5 | [LOAD] |   B5   |   C5   |  <- A5 Red LOADING ZONE (0..11" X): Phase 4 PARK (+5)
 *     +--------+--------+--------+
 *   4 |   A4   |   B4   | [CELL] |  <- C4 Red Far CELL (Tags 30-33): tips UP after Tip #1
 *     +--------+--------+--------+
 *   3 |[FLOWER]|   B3   | [CELL] |  <- C3 Red Audience CELL (Tags 34-37): starts UP w/ 3 NECTAR
 *     +--------+--------+--------+
 *   2 | [BOT]  |   B2   |   C2   |  <- A2 South half (9",30"): Start clear of A2/A3 Flower (G304.D)
 *     +--------+--------+--------+
 *   1 |[GARDEN]|   B1   |   C1   |  <- A1 Red GARDEN (0..23" X, 0..2" Y): 4 staged POLLEN
 *     +--------+--------+--------+---
 *        South / Audience Wall (Y = 0")   Cols A (0-24"), B (24-48"), C (48-72")
 */
@Autonomous(name = "BumbleBot: Red 2-Tip + Park (Simulink + HuskyLens)", group = "BIOBUZZ Example")
public class BumbleBotRedTwoTipAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        BumbleBotAutoDriver driver = new BumbleBotAutoDriver(this);
        driver.init();
        driver.waitForStartWithLiveTelemetry(RedHiveCellTarget.RED_AUDIENCE_CELL);

        try {
            // =================================================================
            // PHASE 1: LEAVE WALL (A2 -> B2) & SCORE HIVE TIP #1 ON C3 (+23 pts)
            // =================================================================
            driver.driveToOffset("1A: LEAVE Wall -> B2 (31,30)",
                    22.0, 0.0, 0.0, 0.70,
                    false, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 2.0);
            driver.turnToHeading("1B: Face C3 Audience CELL (+42 deg)",
                    42.0, 0.55, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 1.1);

            int tip1Shots = driver.alignWithHuskyLensAndShoot(
                    "1C: HuskyLens Lock C3 & Fire 4 Preloads",
                    RedHiveCellTarget.RED_AUDIENCE_CELL, 4, 1.8, 3.2);

            // Section 10.5.1: Let HIVE finish tipping onto its damper so C4 swings UP
            driver.holdMotionless("1D: HIVE Tip #1 Damper Settle", 0.70);

            double parkStrafeLeftInches = -22.0; // Default if skipping straight from B2 -> B5 -> A5
            boolean reachedB5 = false;

            // Rule G407 Guard: Only sweep 4 Garden POLLEN if our hopper is verified empty!
            if (driver.canRun() && tip1Shots == 4) {

                // =============================================================
                // PHASE 2: SWEEP A1 GARDEN -> TRANSIT TO A4/B4 SWEET SPOT -> FIRE C4
                // =============================================================
                driver.turnToHeading("2A: Face South Toward Audience Wall (-90 deg)", -90.0, 0.55, 1.1);
                driver.driveToOffset("2B: Drive South to Garden Lane (31,10)",
                        20.0, 0.0, -90.0, 0.65, false, 0.0f, 1.6);

                driver.turnToHeading("2C: Face West Along A1 Garden (180 deg)", 180.0, 0.55, 1.1);
                driver.driveToOffset("2D: Sweep 4 Staged POLLEN in A1 Garden",
                        20.0, 0.0, 180.0, 0.45, true, 0.0f, 2.0);

                // Transit A1 (11,10) -> A4/B4 Seam (20,82): 72 in. at +83 deg stays strictly in Cols A-B
                // and lands ~40 in. from C4 (60,84) — right at the ~42 in. shooter sweet spot!
                // CRITICAL (G407 & G409): runIntake = false so we never grab a 5th ball or HIVE spill!
                driver.turnToHeading("2E: Aim North to A4/B4 Lane (+83 deg)", 83.0, 0.60, 1.2);
                driver.driveToOffset("2F: Transit A1 -> A4/B4 (72 in., Intake OFF)",
                        72.0, 0.0, 83.0, 0.78, false, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 3.0);

                driver.turnToHeading("2G: Face East Toward C4 Far CELL (0 deg)",
                        0.0, 0.55, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 1.0);
                int tip2VolleyA = driver.alignWithHuskyLensAndShoot(
                        "2H: HuskyLens Lock C4 & Fire 4 Garden POLLEN",
                        RedHiveCellTarget.RED_FAR_CELL, 4, 1.6, 3.2);

                // Rule G407 Guard: Only pull Flower POLLEN if all 4 Garden balls were launched
                if (driver.canRun() && tip2VolleyA == 4) {

                    // =========================================================
                    // PHASE 3: B6/C6 NORTH FLOWER RETRIEVAL -> FINISH HIVE TIP #2 (+20 pts)
                    // =========================================================
                    // (20,82) -> B6/C6 North Flower (45,134): +64 deg, 54 in. transit + 4 in. grab
                    driver.turnToHeading("3A: Face North Flower B6/C6 (+64 deg)", 64.0, 0.55, 1.1);
                    driver.driveToOffset("3B: Approach B6/C6 Flower (54 in., Intake OFF)",
                            54.0, 0.0, 64.0, 0.72, false, 0.0f, 2.4);

                    // Rule G418.B: Pull POLLEN from bottom Retrieval Opening only (1.1 s grab <= 4 balls)
                    driver.driveToOffset("3C: Retrieve POLLEN from Flower Bottom",
                            4.0, 0.0, 64.0, 0.35, true, 0.0f, 1.1);

                    // Reverse -26 in. to B5 (34,110) with Intake OFF (G407), turn -45 deg toward C4 (~37 in.)
                    driver.driveToOffset("3D: Reverse to B5 Shooting Zone (Intake OFF)",
                            -26.0, 0.0, 64.0, 0.60, false, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 1.6);
                    driver.turnToHeading("3E: Face C4 Far CELL (-45 deg)",
                            -45.0, 0.55, HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR, 1.2);

                    driver.alignWithHuskyLensAndShoot(
                            "3F: HuskyLens Lock C4 & Fire Flower POLLEN (Tip #2!)",
                            RedHiveCellTarget.RED_FAR_CELL, 3, 1.5, 2.7);
                    parkStrafeLeftInches = -25.0; // B5 (34,110) -> A5 (9,110)
                    reachedB5 = true;
                } else if (driver.canRun()) {
                    // Fallback from A4/B4 (20,82) -> drive +28 in. North to (20,110) before strafing into A5
                    driver.turnToHeading("4-FB: Face North Toward A5/B5 (+90 deg)", 90.0, 0.60, 1.1);
                    driver.driveToOffset("4-FB: Advance to Row 5", 28.0, 0.0, 90.0, 0.70, false, 0.0f, 1.5);
                    parkStrafeLeftInches = -11.0; // (20,110) -> A5 (9,110)
                    reachedB5 = true;
                }
            }

            // =================================================================
            // PHASE 4: MECANUM STRAFE PARK IN RED LOADING ZONE (Tile A5, +5 pts)
            // =================================================================
            driver.turnToHeading("4A: Square North for Loading Zone Strafe (+90 deg)", 90.0, 0.60, 1.1);
            if (!reachedB5 && driver.canRun()) {
                driver.driveToOffset("4-FB: Advance B2 -> B5", 80.0, 0.0, 90.0, 0.75, false, 0.0f, 2.8);
            }
            driver.driveToOffset("4B: Mecanum Strafe Left -> A5 LOADING ZONE",
                    0.0, parkStrafeLeftInches, 90.0, 0.70, false, 0.0f, 2.0);
        } finally {
            // Rule G403: Stop all motors before 29.3s and never issue post-cutoff actuator commands
            driver.shutdownSafely();
        }

        while (opModeIsActive()) {
            sleep(20);
        }
    }
}
