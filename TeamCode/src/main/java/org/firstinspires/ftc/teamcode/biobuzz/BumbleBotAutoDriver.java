package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.biobuzz.HuskyLensHiveTracker.RedHiveCellTarget;

/**
 * BumbleBotAutoDriver
 * ===================
 * Reusable autonomous helper wrapping {@link BumbleBotHardware}, {@link BumbleBotSimulinkTeleop},
 * {@link HuskyLensHiveTracker}, and {@link FixedStepPacer} so OpMode scripts stay short and readable.
 *
 * Enforces:
 *   - Strict Sense -> Compute -> Actuate -> 50 Hz Pacing per tick
 *   - Hard {@code 29.3 s} AUTO safety cutoff (Rule G403: motionless during 8 s transition)
 *   - No blind firing without a fresh HuskyLens target lock (Rules G417 & G405)
 *   - Verified {@code shotsFired} counting directly from {@code y.feederPushActive} (Rule G407)
 */
public class BumbleBotAutoDriver {

    public static final double SAFE_AUTO_CUTOFF_SEC = 29.3;

    private static final double KP_DRIVE_INCHES  = 0.055;
    private static final double KP_STRAFE_INCHES = 0.065;
    private static final double KP_HEADING_DEG   = 0.022;
    private static final double MIN_MOVE_COMMAND = 0.16;

    // Require target tag visibility within the last 5 ticks (0.10 s) of Step A to fire safely
    private static final int MAX_MISSED_FRAMES_FOR_LOCK = 5;

    private final LinearOpMode opMode;
    private final BumbleBotHardware hardware        = new BumbleBotHardware();
    private final BumbleBotSimulinkTeleop simulink  = new BumbleBotSimulinkTeleop();
    private final HuskyLensHiveTracker huskyTracker = new HuskyLensHiveTracker();
    private final FixedStepPacer pacer              = new FixedStepPacer();
    private final VirtualGamepad driverPad          = new VirtualGamepad();
    private final VirtualGamepad operatorPad        = new VirtualGamepad();
    private final BumbleBotSimulinkTeleop.ExtU u    = new BumbleBotSimulinkTeleop.ExtU();
    private final BumbleBotSimulinkTeleop.ExtY y    = new BumbleBotSimulinkTeleop.ExtY();
    private final ElapsedTime matchTimer            = new ElapsedTime();

    private String currentPhase = "INIT";
    private String lastAlert    = "OK";
    private boolean shutDown    = false;

    public BumbleBotAutoDriver(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    /** Initializes hardware, Simulink states, and HuskyLens while keeping actuators motionless (G304.H). */
    public void init() {
        hardware.init(opMode.hardwareMap);
        simulink.initialize();
        huskyTracker.init(opMode.hardwareMap);
    }

    /**
     * Loops cleanly in INIT ({@code opModeInInit()}) with live HuskyLens/Rule reminders, then
     * zeroes the match timer, IMU yaw, and 50 Hz pacer the instant the match starts.
     */
    public void waitForStartWithLiveTelemetry(RedHiveCellTarget previewTarget) {
        while (opMode.opModeInInit()) {
            huskyTracker.update(previewTarget);
            opMode.telemetry.addData("Status", "READY (Motionless per Rule G304.H)");
            opMode.telemetry.addData("Rule G305", "Verify 30s AUTO Timer is ENABLED on Driver Station!");
            opMode.telemetry.addData("Setup G304", "Tile A2 South half (clear of A2/A3 Flower), 4 Pre-load POLLEN");
            opMode.telemetry.addData("IMU Status", hardware.isImuOnline() ? "ONLINE" : "FAILED (Check Hub)");
            opMode.telemetry.addData("HuskyLens (SEN0305)", huskyTracker.isSensorOnline()
                    ? String.format("ONLINE | %s tags seen: %d", previewTarget.label, huskyTracker.getVisibleMatchingTagCount())
                    : "OFFLINE (Dead-reckoning only; shots will abort for G417 safety)");
            opMode.telemetry.update();
            opMode.sleep(50);
        }

        if (opMode.opModeIsActive()) {
            matchTimer.reset();
            hardware.resetHeading(); // Clear any gyro drift accumulated while waiting in INIT
            pacer.reset();
        }
    }

    /** Drives relative forward/strafe inches while holding {@code targetHeadingDeg} via IMU. */
    public void driveToOffset(
            String phaseName,
            double targetForwardInches,
            double targetStrafeRightInches,
            double targetHeadingDeg,
            double maxSpeed,
            boolean runIntake,
            float preSpinShooterTrigger,
            double timeoutSec
    ) {
        if (!canRun()) {
            return;
        }
        currentPhase = phaseName;
        hardware.resetDriveMeasurement();
        ElapsedTime legTimer = new ElapsedTime();

        while (canRun() && legTimer.seconds() < timeoutSec) {
            driverPad.reset();
            operatorPad.reset();

            double fwdError    = targetForwardInches - hardware.getForwardInches();
            double strafeError = targetStrafeRightInches - hardware.getStrafeRightInches();
            double headingErr  = normalizeDegrees(targetHeadingDeg - hardware.getHeadingDeg());

            if (Math.abs(fwdError) <= 1.0 && Math.abs(strafeError) <= 1.0 && Math.abs(headingErr) <= 3.0) {
                break;
            }

            double forwardCmd = computeProportionalCommand(fwdError, 1.0, KP_DRIVE_INCHES, maxSpeed);
            double strafeCmd  = computeProportionalCommand(strafeError, 1.0, KP_STRAFE_INCHES, maxSpeed);
            // IMU yaw is +CCW, whereas Gamepad right_stick_x is +CW -> negate headingErr
            double turnCmd    = computeProportionalCommand(-headingErr, 2.0, KP_HEADING_DEG, 0.45);

            driverPad.setDriveCommand(forwardCmd, strafeCmd, turnCmd);
            operatorPad.right_bumper  = runIntake;
            operatorPad.right_trigger = preSpinShooterTrigger;

            runOneTick(null);
        }

        stopMotorsIfCutoffOrPause(preSpinShooterTrigger);
    }

    /** Rotates in place to {@code targetHeadingDeg} without spinning the shooter. */
    public void turnToHeading(String phaseName, double targetHeadingDeg, double maxTurnSpeed, double timeoutSec) {
        turnToHeading(phaseName, targetHeadingDeg, maxTurnSpeed, 0.0f, timeoutSec);
    }

    /** Rotates in place to {@code targetHeadingDeg} while optionally keeping the shooter pre-spun. */
    public void turnToHeading(
            String phaseName,
            double targetHeadingDeg,
            double maxTurnSpeed,
            float preSpinShooterTrigger,
            double timeoutSec
    ) {
        if (!canRun()) {
            return;
        }
        currentPhase = phaseName;
        ElapsedTime turnTimer = new ElapsedTime();

        while (canRun() && turnTimer.seconds() < timeoutSec) {
            driverPad.reset();
            operatorPad.reset();

            double headingErr = normalizeDegrees(targetHeadingDeg - hardware.getHeadingDeg());
            if (Math.abs(headingErr) <= 2.5) {
                break;
            }

            double turnCmd = computeProportionalCommand(-headingErr, 2.5, KP_HEADING_DEG, maxTurnSpeed);
            driverPad.setDriveCommand(0.0, 0.0, turnCmd);
            operatorPad.right_trigger = preSpinShooterTrigger;
            runOneTick(null);
        }

        stopMotorsIfCutoffOrPause(preSpinShooterTrigger);
    }

    /**
     * Visually aligns BumbleBot and sets flywheel power from HuskyLens tag width, then fires up to
     * {@code shotsToFire} POLLEN using separate alignment and firing budgets.
     *
     * @return Verified number of shots actually latched by Simulink (0 if no recent HuskyLens lock).
     */
    public int alignWithHuskyLensAndShoot(
            String phaseName,
            RedHiveCellTarget targetCell,
            int shotsToFire,
            double maxAlignSec,
            double maxFireSec
    ) {
        if (!canRun()) {
            return 0;
        }
        currentPhase = phaseName;
        float lockedPower = HuskyLensHiveTracker.DEFAULT_PRE_SPIN_PWR;
        int framesSinceLastTag = MAX_MISSED_FRAMES_FOR_LOCK + 1;

        // Step A: Visual Servoing Loop (separate alignment budget)
        ElapsedTime alignTimer = new ElapsedTime();
        while (canRun() && alignTimer.seconds() < maxAlignSec) {
            driverPad.reset();
            operatorPad.reset();

            boolean sawTag = huskyTracker.update(targetCell);
            if (sawTag) {
                framesSinceLastTag = 0;
                lockedPower = huskyTracker.computeShooterTriggerPower();
                driverPad.setDriveCommand(
                        huskyTracker.computeForwardRangeCommand(),
                        0.0,
                        huskyTracker.computeTurnCommand()
                );
            } else {
                framesSinceLastTag++;
            }
            operatorPad.right_trigger = lockedPower;

            runOneTick(targetCell);
            if (sawTag && huskyTracker.isAlignedAndInRange() && y.shooterAtSpeed) {
                break;
            }
        }

        // G417 / G405 Safety Gate: Require a fresh target lock before firing (never fire blindly!)
        if (framesSinceLastTag > MAX_MISSED_FRAMES_FOR_LOCK) {
            lastAlert = "ABORT SHOT: Lost HuskyLens lock on " + targetCell.label;
            stopMotorsIfCutoffOrPause(0.0f);
            return 0;
        }

        // Step B: Dedicated firing budget synced to Simulink's integer feederReady & shooterAtSpeed flags
        int shotsFired = 0;
        ElapsedTime fireTimer = new ElapsedTime();
        for (int shot = 1; shot <= shotsToFire; shot++) {
            if (!canRun() || fireTimer.seconds() >= maxFireSec) {
                break;
            }

            // Wait until flywheel is up to speed AND previous feeder cooldown tick counter has finished
            while (canRun() && fireTimer.seconds() < maxFireSec && (!y.shooterAtSpeed || !y.feederReady)) {
                driverPad.reset();
                operatorPad.reset();
                operatorPad.right_trigger = lockedPower;
                runOneTick(targetCell);
            }
            if (!canRun() || fireTimer.seconds() >= maxFireSec || !y.shooterAtSpeed || !y.feederReady) {
                break;
            }

            // Trigger 1 latched shot and verify Simulink actually activated the feeder push (protects G407!)
            driverPad.reset();
            operatorPad.reset();
            operatorPad.right_trigger = lockedPower;
            operatorPad.a = true;
            runOneTick(targetCell);

            if (y.feederPushActive) {
                shotsFired++;
            }
        }

        // Let the final latched shot complete its 0.22 s push before coasting shooter down
        while (canRun() && fireTimer.seconds() < maxFireSec && y.feederPushActive) {
            driverPad.reset();
            operatorPad.reset();
            operatorPad.right_trigger = lockedPower;
            runOneTick(targetCell);
        }

        stopMotorsIfCutoffOrPause(0.0f);
        return shotsFired;
    }

    /** Holds BumbleBot motionless for {@code seconds} (e.g., waiting for HIVE damper settle per 10.5.1). */
    public void holdMotionless(String phaseName, double seconds) {
        if (!canRun()) {
            return;
        }
        currentPhase = phaseName;
        ElapsedTime waitTimer = new ElapsedTime();
        while (canRun() && waitTimer.seconds() < seconds) {
            driverPad.reset();
            operatorPad.reset();
            runOneTick(null);
        }
    }

    /** Idempotent safe shutdown: stops all 6 motors without touching servos (Rule G403) and terminates Simulink. */
    public void shutdownSafely() {
        if (shutDown) {
            return;
        }
        shutDown = true;
        currentPhase = "COMPLETE: Motionless (Rule G403)";
        driverPad.reset();
        operatorPad.reset();
        hardware.stopMotorsOnly();
        simulink.terminate();
        publishTelemetry(null);
    }

    public boolean canRun() {
        return opMode.opModeIsActive() && matchTimer.seconds() < SAFE_AUTO_CUTOFF_SEC;
    }

    private void runOneTick(RedHiveCellTarget activeTarget) {
        hardware.readSensors();
        u.setFromGamepads(driverPad, operatorPad, hardware.getShooterVelocityTps(), canRun());
        simulink.step(u, y);
        hardware.applyOutputs(y);
        publishTelemetry(activeTarget);
        pacer.waitForNextStep();
    }

    private void stopMotorsIfCutoffOrPause(float holdShooterTrigger) {
        if (!canRun()) {
            hardware.stopMotorsOnly(); // NEVER re-spin shooter after 29.3 s cutoff (Rule G403)!
            return;
        }
        driverPad.reset();
        operatorPad.reset();
        operatorPad.right_trigger = holdShooterTrigger;
        runOneTick(null);
    }

    private void publishTelemetry(RedHiveCellTarget activeTarget) {
        opMode.telemetry.addData("Match Time", "%.1f / 30.0 s (Work %.1f ms)",
                matchTimer.seconds(), pacer.getLastWorkMs());
        opMode.telemetry.addData("Phase", currentPhase);
        opMode.telemetry.addData("Alert", lastAlert);
        opMode.telemetry.addData("IMU Heading", "%.1f deg", hardware.getHeadingDeg());
        opMode.telemetry.addData("Virtual GP1", "LY=%.2f LX=%.2f RX=%.2f",
                driverPad.left_stick_y, driverPad.left_stick_x, driverPad.right_stick_x);
        opMode.telemetry.addData("Virtual GP2", "Intake=%s RT=%.2f A=%s",
                operatorPad.right_bumper, operatorPad.right_trigger, operatorPad.a);
        if (activeTarget != null) {
            opMode.telemetry.addData("HuskyLens", "%s | Tags=%d X=%.0f W=%.1f",
                    activeTarget.label, huskyTracker.getVisibleMatchingTagCount(),
                    huskyTracker.getClusterCenterXPx(), huskyTracker.getAvgTagWidthPx());
        }
        opMode.telemetry.update();
    }

    private static double normalizeDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped > 180.0) {
            wrapped -= 360.0;
        } else if (wrapped < -180.0) {
            wrapped += 360.0;
        }
        return wrapped;
    }

    private static double computeProportionalCommand(double error, double tolerance, double kp, double maxMag) {
        if (Math.abs(error) <= tolerance) {
            return 0.0;
        }
        double cmd = Range.clip(error * kp, -maxMag, maxMag);
        if (Math.abs(cmd) < MIN_MOVE_COMMAND) {
            cmd = Math.copySign(MIN_MOVE_COMMAND, cmd);
        }
        return cmd;
    }
}
