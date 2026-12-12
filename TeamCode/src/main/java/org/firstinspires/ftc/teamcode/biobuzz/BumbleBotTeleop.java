package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * BumbleBotTeleop
 * ===============
 * Start here! Compares directly with {@link BumbleBotSimpleAuto} to show how TeleOp and Autonomous
 * run the exact same fixed-step {@code BumbleBotSimulinkTeleop.step(u, y)} controller at 50 Hz.
 */
@TeleOp(name = "BumbleBot: Simulink TeleOp", group = "BIOBUZZ Example")
public class BumbleBotTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {
        BumbleBotHardware hardware        = new BumbleBotHardware();
        BumbleBotSimulinkTeleop simulink  = new BumbleBotSimulinkTeleop();
        FixedStepPacer pacer              = new FixedStepPacer();
        VirtualGamepad driverPad          = new VirtualGamepad();
        VirtualGamepad operatorPad        = new VirtualGamepad();
        BumbleBotSimulinkTeleop.ExtU u    = new BumbleBotSimulinkTeleop.ExtU();
        BumbleBotSimulinkTeleop.ExtY y    = new BumbleBotSimulinkTeleop.ExtY();

        hardware.init(hardwareMap);
        simulink.initialize();

        telemetry.addLine("BumbleBot Simulink TeleOp Ready (50 Hz Fixed-Step).");
        telemetry.addData("IMU Status", hardware.isImuOnline() ? "ONLINE" : "FAILED (Check Hub Orientation)");
        telemetry.addLine("GP1: Mecanum Drive | LB = 50% Precision Mode");
        telemetry.addLine("GP2: RB/LB = Intake In/Out | RT = Shooter Power | A = Fire");
        telemetry.update();

        waitForStart();
        pacer.reset();

        try {
            while (opModeIsActive()) {
                // 1. SENSE: Bulk-read hub sensors + copy physical gamepads
                hardware.readSensors();
                BumbleBotHardware.copyGamepad(gamepad1, driverPad);
                BumbleBotHardware.copyGamepad(gamepad2, operatorPad);
                u.setFromGamepads(driverPad, operatorPad, hardware.getShooterVelocityTps(), true);

                // 2. COMPUTE: Run one 20 ms Simulink control step
                simulink.step(u, y);

                // 3. ACTUATE: Write motor powers and feeder servo
                hardware.applyOutputs(y);

                telemetry.addData("Heading (deg)", "%.1f", hardware.getHeadingDeg());
                telemetry.addData("Shooter (TPS)", "%.0f / %.0f (Ready: %s)",
                        hardware.getShooterVelocityTps(), y.targetShooterVelocityTps, y.shooterAtSpeed);
                telemetry.addData("Work / Cycle (ms)", "%.1f / %.1f (Overruns: %d)",
                        pacer.getLastWorkMs(), pacer.getLastCycleMs(), pacer.getOverrunCount());
                telemetry.update();

                // 4. PACE: Maintain deterministic Ts = 0.02 s step rate
                pacer.waitForNextStep();
            }
        } finally {
            // Rule G404: Stop all motors without issuing new post-match servo moves, and terminate Simulink
            hardware.stopMotorsOnly();
            simulink.terminate();
        }
    }
}
