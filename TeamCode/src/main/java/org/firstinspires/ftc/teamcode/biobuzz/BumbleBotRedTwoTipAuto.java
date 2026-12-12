package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.HuskyLensHiveTracker.RedHiveCellTarget;

/**
 * BumbleBotRedTwoTipAuto
 * ======================
 * Proof-of-concept FTC Java Autonomous OpMode for FIRST Tech Challenge BIOBUZZ (TU13 Manual).
 *
 * CORE ARCHITECTURE (Why this code looks different from "old-school" motor-by-motor Auto):
 * ----------------------------------------------------------------------------------------
 *   1. Fictional "BumbleBot" uses a Simulink-generated TeleOp controller ({@link BumbleBotSimulinkTeleop})
 *      that already handles mecanum wheel kinematics, closed-loop flywheel velocity control, and the
 *      feeder safety interlock.
 *   2. Rather than duplicating motor equations in Autonomous, this OpMode acts as a "Virtual Drive Team":
 *      it reads the HuskyLens AI camera, IMU heading, and wheel encoders, writes virtual stick/button
 *      values into {@code driverPad} (Gamepad 1) and {@code operatorPad} (Gamepad 2), and calls
 *      {@code simulink.step(driverPad, operatorPad)} every loop cycle!
 *
 * BIOBUZZ RED ALLIANCE FIELD MAP (Manual Section 9.4 Figure 9-5 & Section 10.3.1 Figure 10-2):
 * --------------------------------------------------------------------------------------------
 *   Columns A, B, C = Red Side of Field (Rule G402: stay in A-C during AUTO to avoid interference!)
 *
 *        North / Far Perimeter Wall (Row 6)
 *     +--------+--------+--------+--- ... (Blue Side D, E, F)
 *   6 |   A6   |   B6  [FLOWER]  |        <-- North Red FLOWER (4 POLLEN retrievable from bottom)
 *     +--------+--------+--------+
 *   5 | [LOAD] |   B5   |   C5   |        <-- A5 = Red LOADING ZONE (PARK here at end for +5 pts)
 *     | [ZONE] |        |        |
 *     +--------+--------+--------+
 *   4 |   A4   |   B4   | [CELL] |        <-- C4 = Red Far CELL (Tags 30-33, starts DOWN, tips UP 2nd)
 *     +--------+--------+--------+
 *   3 |[FLOWER]|   B3   | [CELL] |        <-- C3 = Red Audience CELL (Tags 34-37, starts UP w/ 3 NECTAR)
 *     +--------+--------+--------+
 *   2 | [BOT]  |   B2   |   C2   |        <-- A2 = BumbleBot Legal Start (4 pre-loaded POLLEN, Rule G304)
 *     +--------+--------+--------+
 *   1 |[GARDEN]|   B1   |   C1   |        <-- A1 = Red GARDEN (4 staged POLLEN along audience wall)
 *     +--------+--------+--------+---
 *        South / Audience Perimeter Wall (Row 1)
 *           Col A    Col B    Col C
 *
 * AUTONOMOUS ROUTINE & EXPECTED SCORE (48 Points):
 * ------------------------------------------------
 *   - Phase 1 (LEAVE + HIVE Tip #1): Drive off A2 wall (+3 LEAVE), aim at C3 Red Audience CELL using
 *     HuskyLens Learned IDs 1..4 (Tags 34..37), auto-set shooter power, and fire 4 pre-loaded POLLEN.
 *     Combined with the 3 pre-staged Red NECTAR in C3, the HIVE tips (+20 HIVE TIP #1) and swings C4 UP!
 *   - Phase 2 (Garden Sweep -> First 4 POLLEN into C4): Sweep the 4 staged POLLEN from A1 Red GARDEN
 *     (staying <= 4 elements per Rule G407), drive to B4, lock HuskyLens onto C4 (Learned IDs 5..8,
 *     Tags 30..33), and launch all 4 POLLEN into the newly upward C4 CELL.
 *   - Phase 3 (North Flower Retrieval -> Finish HIVE Tip #2): Pull 3 more POLLEN from the bottom
 *     Retrieval Opening of the B6/C6 FLOWER (Manual Section 9.7), back up to B5, re-lock HuskyLens on
 *     C4, and launch them to tip C4 (+20 HIVE TIP #2)!
 *   - Phase 4 (AUTO PARK + Rule G403 Freeze): Strafe/drive into A5 Red LOADING ZONE (+5 PARK) and call
 *     {@code simulink.stopAll()} before 29.3s so the robot is 100% motionless at the 30.0s buzzer.
 */
@Autonomous(name = "BumbleBot: Red 2-Tip + Park (Simulink + HuskyLens)", group = "BIOBUZZ Example")
public class BumbleBotRedTwoTipAuto extends LinearOpMode {

    // Hard safety cutoff before the 30.0s buzzer so we NEVER violate Rule G403
    // (G403: No powered movement during the 8-second AUTO-to-TELEOP transition period).
    private static final double SAFE_AUTO_CUTOFF_SEC = 29.3;

    // Simple proportional gains for dead-reckoning legs between HuskyLens locks
    private static final double KP_DRIVE_INCHES = 0.055;
    private static final double KP_STRAFE_INCHES = 0.065;
    private static final double KP_HEADING_DEG  = 0.022;
    private static final double MIN_MOVE_COMMAND = 0.16;

    // Timing constants for pulsing Gamepad 2 'A' button to feed 1 POLLEN at a time
    private static final double FEED_PUSH_TIME_SEC    = 0.22;
    private static final double FEED_RECOVER_TIME_SEC = 0.22;

    // Pause after launching a tipping volley so the bi-stable HIVE finishes tipping onto its damper
    // (Manual Section 10.5.1 note: launching while a HIVE is mid-tip can disrupt the tip!).
    private static final double HIVE_TIP_SETTLE_SEC   = 0.70;

    // --- Core Subsystems & Virtual Gamepads ---
    private final BumbleBotSimulinkTeleop simulink = new BumbleBotSimulinkTeleop();
    private final HuskyLensHiveTracker huskyTracker = new HuskyLensHiveTracker();
    private final VirtualGamepad driverPad = new VirtualGamepad();
    private final VirtualGamepad operatorPad = new VirtualGamepad();
    private final ElapsedTime matchTimer = new ElapsedTime();

    private String currentPhase = "INIT";

    @Override
    public void runOpMode() {
        // =====================================================================
        // PRE-MATCH INITIALIZATION (Rules G303 & G304)
        // =====================================================================
        // Starting Pose Assumption (Heading = 0.0 deg):
        //   - Back bumper touching the West (Red Alliance) perimeter wall in Tile A2
        //   - Front of robot (intake + fixed shooter + HuskyLens) facing East (+X, toward HIVE)
        //   - Holding 4 pre-loaded POLLEN inside BumbleBot's hopper (Rule G304.G & Rule G407)
        //   - Not touching the A2/A3 FLOWER and not inside the A5 LOADING ZONE (Rule G304.D, G304.E)
        simulink.init(hardwareMap);
        boolean huskyOk = huskyTracker.init(hardwareMap);

        telemetry.addData("Status", "Initialized — Ready for BIOBUZZ Match Start");
        telemetry.addData("HuskyLens (SEN0305)", huskyOk ? "ONLINE (TAG_RECOGNITION)" : "OFFLINE (Fallback Mode)");
        telemetry.addLine("Verify: Tile A2 against Red wall, facing HIVE, 4 Pre-load POLLEN loaded.");
        telemetry.update();

        // Robot remains completely motionless after INIT per Rule G304.H
        waitForStart();
        matchTimer.reset();

        if (!opModeIsActive()) {
            return;
        }

        // =====================================================================
        // PHASE 1: LEAVE WALL & SCORE HIVE TIP #1 (Red Audience CELL C3)
        // =====================================================================
        // Drive 20 in. East off the perimeter wall into Tile B2 while pre-spinning the shooter.
        // Moving clear of the perimeter wall immediately earns +3 LEAVE points (Section 10.5.4).
        currentPhase = "1A: LEAVE Wall -> Tile B2";
        driveToOffset(
                20.0,   // forwardInches (East, off the Red wall)
                0.0,    // strafeRightInches
                10.0,   // targetHeadingDeg (slight CCW angle toward C3 Red Audience CELL)
                0.65,   // maxSpeed
                false,  // runIntake
                HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR,
                2.2     // timeoutSec
        );

        // Lock HuskyLens onto Red Audience CELL (Tags 34..37 -> Learned IDs 1..4), fine-tune
        // BumbleBot's position &shooter RPM from tag width, and launch all 4 pre-loaded POLLEN.
        // Because C3 starts with 3 staged Red NECTAR, adding 4 POLLEN easily tips the HIVE (+20 pts)!
        currentPhase = "1B: HuskyLens Aim & Fire 4 Preloads (Tip #1)";
        alignWithHuskyLensAndShoot(
                RedHiveCellTarget.RED_AUDIENCE_CELL,
                4,      // 4 pre-loaded POLLEN -> Hopper is now EMPTY (0 controlled elements)
                1.8,    // max vision-alignment time before firing
                3.2     // max total firing window
        );

        // Wait briefly so the Audience CELL finishes tipping down and the Far CELL (C4) swings UP!
        currentPhase = "1C: Wait for HIVE Tip #1 Damper Settle";
        holdMotionless(HIVE_TIP_SETTLE_SEC);

        // =====================================================================
        // PHASE 2: SWEEP 4 POLLEN FROM RED GARDEN (Tile A1) & LAUNCH INTO C4
        // =====================================================================
        // Turn to face South-West toward the A1 Red GARDEN corner (-145 deg from initial East heading).
        currentPhase = "2A: Turn Toward Red GARDEN (A1)";
        turnToHeading(-145.0, 0.55, 1.6);

        // Drive into A1 with the ground intake running (Gamepad 2 right_bumper = true) to sweep the
        // line of 4 staged POLLEN along the audience wall (Section 10.3.1.A.ii).
        // Rule G407 Check: Hopper had 0 elements + 4 Garden POLLEN = 4 elements (legal maximum!).
        currentPhase = "2B: Sweep 4 Staged POLLEN in Red GARDEN";
        driveToOffset(
                26.0,   // forwardInches through the 4-Pollen Garden line
                0.0,
                -145.0,
                0.45,   // moderate speed so intake cleanly grabs all 4 POLLEN
                true,   // operatorPad.right_bumper = true (INTAKE ON)
                0.0f,   // shooter off while intaking
                2.6
        );

        // Turn back North-East (+35 deg) and drive up to Tile B4, facing the newly upward Red Far CELL (C4).
        // Notice we stay strictly inside Columns A & B so we never risk Rule G402 (opponent interference)
        // or Rule G409 (catching elements spilling under the HIVE in Column C).
        currentPhase = "2C: Turn & Drive to Tile B4 Shooting Lane";
        turnToHeading(35.0, 0.60, 1.6);
        driveToOffset(
                52.0,   // forwardInches from A1 up to B4
                0.0,
                20.0,   // swing toward East so C4 enters HuskyLens field of view
                0.75,
                true,   // keep intake spinning briefly so the 4th POLLEN seats fully in hopper
                HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR,
                3.0
        );

        // Face C4 (~ -10 deg) and hand off to HuskyLens for Red Far CELL (Tags 30..33 -> Learned IDs 5..8)!
        currentPhase = "2D: HuskyLens Aim & Fire 4 Garden POLLEN into C4";
        turnToHeading(-10.0, 0.50, 1.0);
        alignWithHuskyLensAndShoot(
                RedHiveCellTarget.RED_FAR_CELL,
                4,      // Launch all 4 Garden POLLEN into C4 -> Hopper is EMPTY again (0 elements)
                1.6,
                3.0
        );

        // =====================================================================
        // PHASE 3: RETRIEVE EXTRA POLLEN FROM NORTH FLOWER (B6/C6) TO FINISH TIP #2
        // =====================================================================
        // Teaching Note: Unlike C3 (which started with 3 heavy NECTAR), C4 swung up EMPTY after Tip #1!
        // Just like the robot in the BIOBUZZ video, an empty CELL typically needs ~6 POLLEN to tip.
        // We pull 3 more POLLEN from the bottom Retrieval Opening of the North Red FLOWER (Section 9.7).
        // (Note: Rule G410 forbids placing NECTAR *into the top* of a FLOWER early; retrieving POLLEN
        // from the bottom opening during AUTO is 100% legal and intended by Section 8 & Section 9.7!)
        currentPhase = "3A: Drive to North Red FLOWER (B6/C6) Retrieval Opening";
        turnToHeading(75.0, 0.55, 1.2);
        driveToOffset(
                30.0,   // approach the B6/C6 Flower retrieval slot at the bottom of the wall
                0.0,
                75.0,
                0.45,
                true,   // operatorPad.right_bumper = true (pull POLLEN from bottom opening)
                0.0f,
                2.2
        );

        // Back away from the North wall to Tile B5 and rotate toward C4 (approx -35 deg from East)
        currentPhase = "3B: Back Up to Tile B5 & Face C4";
        driveToOffset(
                -18.0,  // reverse 18 in. back into B5 shooting position
                0.0,
                75.0,
                0.55,
                true,   // finish seating retrieved POLLEN
                HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR,
                1.5
        );
        turnToHeading(-35.0, 0.55, 1.3);

        // Re-lock HuskyLens onto C4 (Tags 30..33) and launch the retrieved POLLEN to trigger HIVE Tip #2!
        currentPhase = "3C: HuskyLens Aim & Fire Flower POLLEN (Tip #2!)";
        alignWithHuskyLensAndShoot(
                RedHiveCellTarget.RED_FAR_CELL,
                3,      // 4 earlier + 3 now = 7 POLLEN in C4 -> HIVE TIP #2 (+20 pts)!
                1.4,
                2.4
        );

        // =====================================================================
        // PHASE 4: PARK IN RED LOADING ZONE (Tile A5) & STOP MOTIONLESS (Rule G403)
        // =====================================================================
        // From Tile B5, the Red LOADING ZONE (Tile A5) is directly West (~22 in. behind/left).
        // Even touching the tape line of the 23" x 11" LOADING ZONE earns +5 AUTO PARK (Section 10.5.4).
        currentPhase = "4: Park in Red LOADING ZONE (Tile A5)";
        turnToHeading(0.0, 0.55, 1.0);
        driveToOffset(
                -22.0,  // back straight West into Tile A5 Red LOADING ZONE
                0.0,
                0.0,
                0.60,
                false,
                0.0f,
                2.0
        );

        // CRITICAL (BIOBUZZ Rule G403): De-energize all motors and servos BEFORE the 30.0s buzzer
        // so BumbleBot sits completely motionless through the 8-second AUTO-to-TELEOP transition!
        currentPhase = "COMPLETE: Parked & Motionless (Rule G403)";
        driverPad.reset();
        operatorPad.reset();
        simulink.stopAll();
        publishTelemetry(null);

        // Wait cleanly until the Driver Station 30-second AUTO timer stops the OpMode
        while (opModeIsActive()) {
            simulink.stopAll();
            idle();
        }
    }

    // =========================================================================
    // VIRTUAL-GAMEPAD HELPER METHODS (All commands flow into simulink.step!)
    // =========================================================================

    /**
     * Uses the HuskyLens in TAG_RECOGNITION mode to visually align BumbleBot's fixed shooter and
     * distance to {@code targetCell}, sets {@code operatorPad.right_trigger} to the distance-matched
     * shooter power, waits for the Simulink flywheel interlock, and pulses {@code operatorPad.a}
     * {@code shotsToFire} times.
     */
    private void alignWithHuskyLensAndShoot(
            RedHiveCellTarget targetCell,
            int shotsToFire,
            double maxAlignSec,
            double maxTotalSec
    ) {
        ElapsedTime stepTimer = new ElapsedTime();
        float lockedShooterPower = HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR;

        // --- Step A: Visual Servoing Loop (Position Robot + Set Shooter Power) ---
        while (opModeIsActive() && hasSafeTimeRemaining() && stepTimer.seconds() < maxAlignSec) {
            driverPad.reset();
            operatorPad.reset();

            boolean sawTag = huskyTracker.update(targetCell);
            lockedShooterPower = huskyTracker.computeShooterTriggerPower();
            operatorPad.right_trigger = lockedShooterPower; // Spin flywheel continuously while aiming

            if (sawTag) {
                double forwardCmd = huskyTracker.computeForwardRangeCommand();
                double turnCmd    = huskyTracker.computeTurnCommand();
                driverPad.left_bumper = true; // Use Simulink 50% precision mode for smooth visual lock
                driverPad.setDriveCommand(forwardCmd, 0.0, turnCmd);

                if (huskyTracker.isAlignedAndInRange() && simulink.isShooterAtSpeed()) {
                    break; // Locked onto the HIVE CELL and flywheel is at target RPM!
                }
            }

            simulink.step(driverPad, operatorPad);
            publishTelemetry(targetCell);
        }

        // --- Step B: Hold Chassis Still & Pulse Virtual 'A' Button to Launch POLLEN ---
        for (int shot = 1; shot <= shotsToFire; shot++) {
            if (!opModeIsActive() || !hasSafeTimeRemaining() || stepTimer.seconds() >= maxTotalSec) {
                break;
            }

            // Refresh shooter power one last time if the tag is still in view
            if (huskyTracker.update(targetCell)) {
                lockedShooterPower = huskyTracker.computeShooterTriggerPower();
            }

            // Wait briefly (up to 0.35s) if flywheel needs a moment to recover RPM between balls
            ElapsedTime spinWait = new ElapsedTime();
            while (opModeIsActive() && hasSafeTimeRemaining()
                    && !simulink.isShooterAtSpeed() && spinWait.seconds() < 0.35) {
                driverPad.reset();
                operatorPad.reset();
                operatorPad.right_trigger = lockedShooterPower;
                simulink.step(driverPad, operatorPad);
                publishTelemetry(targetCell);
            }

            // Press and hold Virtual Gamepad 2 'A' button to push 1 POLLEN into the flywheel
            ElapsedTime pulseTimer = new ElapsedTime();
            while (opModeIsActive() && hasSafeTimeRemaining() && pulseTimer.seconds() < FEED_PUSH_TIME_SEC) {
                driverPad.reset();
                operatorPad.reset();
                operatorPad.right_trigger = lockedShooterPower;
                operatorPad.a = true; // <-- Virtual operator presses 'A' to fire!
                simulink.step(driverPad, operatorPad);
                publishTelemetry(targetCell);
            }

            // Release 'A' button so feeder servo retracts and next POLLEN drops into chamber
            pulseTimer.reset();
            while (opModeIsActive() && hasSafeTimeRemaining() && pulseTimer.seconds() < FEED_RECOVER_TIME_SEC) {
                driverPad.reset();
                operatorPad.reset();
                operatorPad.right_trigger = lockedShooterPower;
                operatorPad.a = false;
                simulink.step(driverPad, operatorPad);
                publishTelemetry(targetCell);
            }
        }

        // Release trigger and stop chassis at end of volley
        driverPad.reset();
        operatorPad.reset();
        simulink.step(driverPad, operatorPad);
    }

    /**
     * Dead-reckoning mecanum move (used when HIVE AprilTags are behind the robot during intaking/parking).
     * Drives {@code targetForwardInches} and {@code targetStrafeRightInches} while holding
     * {@code targetHeadingDeg} with the IMU — feeding all commands through {@code simulink.step()}.
     */
    private void driveToOffset(
            double targetForwardInches,
            double targetStrafeRightInches,
            double targetHeadingDeg,
            double maxSpeed,
            boolean runIntake,
            float preSpinShooterTrigger,
            double timeoutSec
    ) {
        simulink.resetDriveMeasurement();
        ElapsedTime legTimer = new ElapsedTime();

        while (opModeIsActive() && hasSafeTimeRemaining() && legTimer.seconds() < timeoutSec) {
            driverPad.reset();
            operatorPad.reset();

            double fwdError    = targetForwardInches - simulink.getForwardInches();
            double strafeError = targetStrafeRightInches - simulink.getStrafeRightInches();
            double headingErr  = normalizeDegrees(targetHeadingDeg - simulink.getHeadingDeg());

            if (Math.abs(fwdError) <= 1.0 && Math.abs(strafeError) <= 1.0 && Math.abs(headingErr) <= 3.0) {
                break; // Arrived at target waypoint!
            }

            double forwardCmd = computeProportionalCommand(fwdError, 1.0, KP_DRIVE_INCHES, maxSpeed);
            double strafeCmd  = computeProportionalCommand(strafeError, 1.0, KP_STRAFE_INCHES, maxSpeed);
            // Note: IMU yaw is +CCW, whereas Gamepad right_stick_x is +CW, so negate headingErr!
            double turnCmd    = Range.clip(-headingErr * KP_HEADING_DEG, -0.45, 0.45);

            driverPad.setDriveCommand(forwardCmd, strafeCmd, turnCmd);
            operatorPad.right_bumper  = runIntake;
            operatorPad.right_trigger = preSpinShooterTrigger;

            simulink.step(driverPad, operatorPad);
            publishTelemetry(null);
        }

        driverPad.reset();
        operatorPad.reset();
        operatorPad.right_trigger = preSpinShooterTrigger;
        simulink.step(driverPad, operatorPad);
    }

    /**
     * Rotates BumbleBot in place to {@code targetHeadingDeg} using IMU yaw feedback and virtual
     * {@code driverPad.right_stick_x}.
     */
    private void turnToHeading(double targetHeadingDeg, double maxTurnSpeed, double timeoutSec) {
        ElapsedTime turnTimer = new ElapsedTime();

        while (opModeIsActive() && hasSafeTimeRemaining() && turnTimer.seconds() < timeoutSec) {
            driverPad.reset();
            operatorPad.reset();

            double headingErr = normalizeDegrees(targetHeadingDeg - simulink.getHeadingDeg());
            if (Math.abs(headingErr) <= 2.5) {
                break;
            }

            // Positive headingErr means we need to turn CCW (left -> negative right_stick_x)
            double turnCmd = computeProportionalCommand(-headingErr, 2.5, KP_HEADING_DEG, maxTurnSpeed);
            driverPad.setDriveCommand(0.0, 0.0, turnCmd);

            simulink.step(driverPad, operatorPad);
            publishTelemetry(null);
        }

        driverPad.reset();
        operatorPad.reset();
        simulink.step(driverPad, operatorPad);
    }

    /** Keeps BumbleBot motionless for {@code seconds} while continuing to service telemetry. */
    private void holdMotionless(double seconds) {
        ElapsedTime waitTimer = new ElapsedTime();
        while (opModeIsActive() && hasSafeTimeRemaining() && waitTimer.seconds() < seconds) {
            driverPad.reset();
            operatorPad.reset();
            simulink.step(driverPad, operatorPad);
            publishTelemetry(null);
        }
    }

    /** Returns true while match time is safely below the 29.3s cutoff (protects against Rule G403 fouls). */
    private boolean hasSafeTimeRemaining() {
        return matchTimer.seconds() < SAFE_AUTO_CUTOFF_SEC;
    }

    /** Wraps any angle difference into [-180.0, +180.0] degrees so the robot always turns the short way. */
    private static double normalizeDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    /**
     * Converts a position or angle error into a bounded virtual stick command:
     *   - Returns 0.0 once inside {@code tolerance} so solved axes never oscillate.
     *   - Enforces {@link #MIN_MOVE_COMMAND} outside {@code tolerance} so the robot overcomes static friction.
     */
    private static double computeProportionalCommand(
            double error,
            double tolerance,
            double kp,
            double maxMagnitude
    ) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        double rawCmd  = error * kp;
        double clipped = Range.clip(rawCmd, -maxMagnitude, maxMagnitude);
        if (Math.abs(clipped) < MIN_MOVE_COMMAND) {
            clipped = Math.copySign(MIN_MOVE_COMMAND, clipped);
        }
        return clipped;
    }

    /** Sends clear, student-friendly live diagnostics to the FTC Driver Station screen. */
    private void publishTelemetry(RedHiveCellTarget activeTarget) {
        telemetry.addData("Match Time", "%.1f / 30.0 s", matchTimer.seconds());
        telemetry.addData("Phase", currentPhase);
        telemetry.addData("IMU Heading", "%.1f deg", simulink.getHeadingDeg());
        telemetry.addData("Virtual GP1 (Drive)", "LY=%.2f LX=%.2f RX=%.2f",
                driverPad.left_stick_y, driverPad.left_stick_x, driverPad.right_stick_x);
        telemetry.addData("Virtual GP2 (Mech)", "Intake=%s Trigger=%.2f Fire(A)=%s",
                operatorPad.right_bumper, operatorPad.right_trigger, operatorPad.a);
        if (activeTarget != null) {
            telemetry.addData("HuskyLens Target", "%s (Tags seen: %d)",
                    activeTarget.label, huskyTracker.getVisibleMatchingTagCount());
            telemetry.addData("HuskyLens Box", "CenterX=%.0f px | AvgWidth=%.1f px",
                    huskyTracker.getClusterCenterXPx(), huskyTracker.getAvgTagWidthPx());
        }
        telemetry.update();
    }
}
