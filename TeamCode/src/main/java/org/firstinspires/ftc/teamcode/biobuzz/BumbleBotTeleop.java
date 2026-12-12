package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * BumbleBotTeleop
 * ===============
 * Short companion TeleOp OpMode included so students can compare TeleOp and Autonomous side-by-side.
 *
 * Notice how simple TeleOp is when the control laws live inside {@link BumbleBotSimulinkTeleop}:
 *   - TeleOp copies the physical human gamepads (gamepad1, gamepad2) into VirtualGamepads
 *     and calls {@code simulink.step(driverPad, operatorPad)}.
 *   - Autonomous ({@link BumbleBotRedTwoTipAuto}) computes virtual stick/button values from
 *     the HuskyLens, IMU, and encoders, and calls THE EXACT SAME {@code simulink.step(...)}!
 */
@TeleOp(name = "BumbleBot: Simulink TeleOp", group = "BIOBUZZ Example")
public class BumbleBotTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {
        BumbleBotSimulinkTeleop simulink = new BumbleBotSimulinkTeleop();
        VirtualGamepad driverPad = new VirtualGamepad();
        VirtualGamepad operatorPad = new VirtualGamepad();

        simulink.init(hardwareMap);
        telemetry.addLine("BumbleBot Simulink TeleOp Initialized.");
        telemetry.addLine("GP1: Mecanum Drive | LB = Slow Mode");
        telemetry.addLine("GP2: RB/LB = Intake In/Out | RT = Shooter Power | A = Fire");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            driverPad.copyFromPhysicalGamepad(gamepad1);
            operatorPad.copyFromPhysicalGamepad(gamepad2);

            simulink.step(driverPad, operatorPad);

            telemetry.addData("Heading (deg)", "%.1f", simulink.getHeadingDeg());
            telemetry.addData("Shooter (TPS)", "%.0f / %.0f (Ready: %s)",
                    simulink.getShooterVelocityTps(),
                    simulink.getTargetShooterVelocityTps(),
                    simulink.isShooterAtSpeed());
            telemetry.update();
        }

        // Rule G404: Robots must be motionless at the end of TELEOP.
        simulink.stopAll();
    }
}
