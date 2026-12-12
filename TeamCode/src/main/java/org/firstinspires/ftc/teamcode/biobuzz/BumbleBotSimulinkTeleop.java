package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * BumbleBotSimulinkTeleop
 * =======================
 * Fictional Java wrapper representing the Simulink-generated TeleOp controller for "BumbleBot".
 *
 * TEACHING NOTE — HOW SIMULINK & JAVA WORK TOGETHER:
 * --------------------------------------------------
 * In a Simulink-based FTC workflow, the control-systems diagrams (mecanum wheel mixing,
 * flywheel velocity PID, feeder safety interlock, slow-mode scaling) are modeled in Simulink
 * and exported as a periodic step function that runs once every control cycle (~20 ms / 50 Hz):
 *
 *     Inputs (gamepad1, gamepad2, motor feedback) ---> [ Simulink Model Step ] ---> Actuator Commands
 *
 * Because this is a fictional proof-of-concept robot so you can study the architecture without
 * copying hardware-specific code onto your real robot, this class implements the Java equivalent
 * of that generated Simulink model_step() method alongside read-only navigation sensors.
 *
 * FICTIONAL BUMBLEBOT HARDWARE MAP NAMES:
 * ---------------------------------------
 *   Drive Motors (Mecanum): "fl_drive", "fr_drive", "bl_drive", "br_drive"
 *   Intake Motor:           "pollen_intake"
 *   Fixed Shooter Flywheel: "hive_shooter"   (DcMotorEx with encoder for RPM control)
 *   Pollen Feeder Servo:    "pollen_feeder"  (pushes 1 POLLEN at a time into the flywheel)
 *   Control Hub IMU:        "imu"
 */
public class BumbleBotSimulinkTeleop {

    // --- Fictional BumbleBot Physical Constants (DO NOT copy blindly to a real robot!) ---
    private static final double WHEEL_DIAMETER_INCHES = 3.78;     // 96 mm mecanum wheels
    private static final double TICKS_PER_MOTOR_REV   = 537.7;    // ~312 RPM yellow-jacket planetary motor
    private static final double TICKS_PER_INCH        =
            TICKS_PER_MOTOR_REV / (Math.PI * WHEEL_DIAMETER_INCHES);
    private static final double STRAFE_SLIP_FACTOR    = 1.12;     // Mecanum rollers slip ~12% sideways

    // Fixed-angle shooter constants
    private static final double SHOOTER_MAX_TICKS_PER_SEC   = 2400.0;
    private static final double SHOOTER_SPEED_TOLERANCE_TPS = 90.0;

    // Feeder servo positions
    private static final double FEEDER_RETRACTED_POS = 0.15;
    private static final double FEEDER_PUSH_POS      = 0.72;

    // --- Hardware References ---
    private DcMotorEx frontLeftDrive;
    private DcMotorEx frontRightDrive;
    private DcMotorEx backLeftDrive;
    private DcMotorEx backRightDrive;

    private DcMotor pollenIntake;
    private DcMotorEx hiveShooter;
    private Servo pollenFeeder;
    private IMU imu;

    // --- Internal Simulink State Variables ---
    private double targetShooterVelocityTps = 0.0;
    private boolean shooterAtSpeed = false;

    // Encoder zero-offsets so Autonomous can measure leg distances without resetting Simulink's motors
    private int flZeroOffset = 0;
    private int frZeroOffset = 0;
    private int blZeroOffset = 0;
    private int brZeroOffset = 0;

    /**
     * Equivalent to Simulink's {@code model_initialize()}: binds hardware from the FTC HardwareMap
     * and sets safe initial states (Rule G304.H: robot must remain motionless during INIT!).
     */
    public void init(HardwareMap hardwareMap) {
        frontLeftDrive  = hardwareMap.get(DcMotorEx.class, "fl_drive");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "fr_drive");
        backLeftDrive   = hardwareMap.get(DcMotorEx.class, "bl_drive");
        backRightDrive  = hardwareMap.get(DcMotorEx.class, "br_drive");

        pollenIntake = hardwareMap.get(DcMotor.class, "pollen_intake");
        hiveShooter  = hardwareMap.get(DcMotorEx.class, "hive_shooter");
        pollenFeeder = hardwareMap.get(Servo.class, "pollen_feeder");

        // Left-side motors typically need reversing on a bevel/belt mecanum chassis
        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        // BRAKE mode helps the robot stop crisply in the LOADING ZONE before the 0:30 buzzer (Rule G403)
        for (DcMotorEx motor : new DcMotorEx[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // Shooter uses built-in closed-loop velocity control (RUN_USING_ENCODER)
        hiveShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hiveShooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Initialize the Control Hub's onboard IMU for field/robot heading
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters imuParams = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                )
        );
        imu.initialize(imuParams);
        imu.resetYaw();

        resetDriveMeasurement();
        // NOTE: Do NOT command servo movement during init if it would make the robot twitch after
        // completion of initialization; set safe zero powers on all motors.
        stopMotorsOnly();
    }

    /**
     * Equivalent to Simulink's {@code model_step()}: consumes one frame of Driver + Operator
     * gamepad inputs and updates every motor and servo on BumbleBot.
     *
     * Both TeleOp (human gamepads) and Autonomous (virtual gamepads) call THIS EXACT METHOD.
     *
     * @param driverPad   Gamepad 1 inputs (mecanum translation & rotation)
     * @param operatorPad Gamepad 2 inputs (intake, continuous shooter power, feeder button)
     */
    public void step(VirtualGamepad driverPad, VirtualGamepad operatorPad) {
        // ---------------------------------------------------------------------
        // 1. MECANUM DRIVETRAIN SUBSYSTEM (Gamepad 1)
        // ---------------------------------------------------------------------
        double speedScale = driverPad.left_bumper ? 0.50 : 1.00;
        double forward = -driverPad.left_stick_y * speedScale; // Negate FTC Y-axis so + = forward
        double strafe  =  driverPad.left_stick_x * speedScale;
        double turn    =  driverPad.right_stick_x * speedScale;

        double flPower = forward + strafe + turn;
        double frPower = forward - strafe - turn;
        double blPower = forward - strafe + turn;
        double brPower = forward + strafe - turn;

        // Normalize wheel powers so no motor exceeds [-1.0, +1.0] while preserving direction ratio
        double maxMagnitude = Math.max(1.0,
                Math.max(Math.abs(flPower),
                Math.max(Math.abs(frPower),
                Math.max(Math.abs(blPower), Math.abs(brPower)))));

        frontLeftDrive.setPower(flPower / maxMagnitude);
        frontRightDrive.setPower(frPower / maxMagnitude);
        backLeftDrive.setPower(blPower / maxMagnitude);
        backRightDrive.setPower(brPower / maxMagnitude);

        // ---------------------------------------------------------------------
        // 2. GROUND POLLEN INTAKE SUBSYSTEM (Gamepad 2 Bumpers)
        // ---------------------------------------------------------------------
        if (operatorPad.right_bumper) {
            pollenIntake.setPower(1.0);    // Intake POLLEN inward
        } else if (operatorPad.left_bumper) {
            pollenIntake.setPower(-0.85);  // Reverse to clear / avoid >4 elements (Rule G407)
        } else {
            pollenIntake.setPower(0.0);
        }

        // ---------------------------------------------------------------------
        // 3. FIXED SHOOTER & FEEDER INTERLOCK SUBSYSTEM (Gamepad 2 Trigger + A)
        // ---------------------------------------------------------------------
        double requestedPower = Range.clip(operatorPad.right_trigger, 0.0, 1.0);
        targetShooterVelocityTps = requestedPower * SHOOTER_MAX_TICKS_PER_SEC;
        hiveShooter.setVelocity(targetShooterVelocityTps);

        double actualVelocityTps = hiveShooter.getVelocity();
        shooterAtSpeed = (targetShooterVelocityTps > 200.0)
                && (Math.abs(actualVelocityTps - targetShooterVelocityTps) <= SHOOTER_SPEED_TOLERANCE_TPS);

        // Simulink Interlock: Only push a POLLEN into the flywheel when operator presses 'A'
        // AND the flywheel has actually spun up to the requested speed (prevents weak/short shots!).
        if (operatorPad.a && shooterAtSpeed) {
            pollenFeeder.setPosition(FEEDER_PUSH_POS);
        } else {
            pollenFeeder.setPosition(FEEDER_RETRACTED_POS);
        }
    }

    /**
     * Immediately commands zero power on all motors and retracts the feeder.
     *
     * CRITICAL FOR BIOBUZZ RULE G403:
     * Robots MUST be motionless during the 8-second transition period between AUTO and TELEOP.
     * Calling stopAll() at the end of Autonomous guarantees no lingering motor commands remain active.
     */
    public void stopAll() {
        stopMotorsOnly();
        pollenFeeder.setPosition(FEEDER_RETRACTED_POS);
    }

    private void stopMotorsOnly() {
        frontLeftDrive.setPower(0.0);
        frontRightDrive.setPower(0.0);
        backLeftDrive.setPower(0.0);
        backRightDrive.setPower(0.0);
        pollenIntake.setPower(0.0);
        hiveShooter.setVelocity(0.0);
        targetShooterVelocityTps = 0.0;
        shooterAtSpeed = false;
    }

    // =========================================================================
    // READ-ONLY SENSOR FEEDBACK FOR AUTONOMOUS NAVIGATION & TELEMETRY
    // =========================================================================

    /** Zeroes the relative distance measurement before starting a new Autonomous drive leg. */
    public void resetDriveMeasurement() {
        flZeroOffset = frontLeftDrive.getCurrentPosition();
        frZeroOffset = frontRightDrive.getCurrentPosition();
        blZeroOffset = backLeftDrive.getCurrentPosition();
        brZeroOffset = backRightDrive.getCurrentPosition();
    }

    /** Returns forward distance traveled (in inches) since the last {@link #resetDriveMeasurement()}. */
    public double getForwardInches() {
        double avgTicks = ((frontLeftDrive.getCurrentPosition() - flZeroOffset)
                + (frontRightDrive.getCurrentPosition() - frZeroOffset)
                + (backLeftDrive.getCurrentPosition() - blZeroOffset)
                + (backRightDrive.getCurrentPosition() - brZeroOffset)) / 4.0;
        return avgTicks / TICKS_PER_INCH;
    }

    /** Returns rightward strafe distance (in inches) since the last {@link #resetDriveMeasurement()}. */
    public double getStrafeRightInches() {
        double strafeTicks = ((frontLeftDrive.getCurrentPosition() - flZeroOffset)
                - (frontRightDrive.getCurrentPosition() - frZeroOffset)
                - (backLeftDrive.getCurrentPosition() - blZeroOffset)
                + (backRightDrive.getCurrentPosition() - brZeroOffset)) / 4.0;
        return strafeTicks / (TICKS_PER_INCH * STRAFE_SLIP_FACTOR);
    }

    /**
     * Returns robot yaw angle in degrees from the IMU:
     *   0.0 deg = initial starting heading,
     *   positive (+) = counter-clockwise (left),
     *   negative (-) = clockwise (right).
     */
    public double getHeadingDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    /** Resets IMU yaw to 0.0 degrees at the robot's starting wall orientation. */
    public void resetHeading() {
        imu.resetYaw();
    }

    /** True when the fixed shooter flywheel is spun up within tolerance of the requested trigger speed. */
    public boolean isShooterAtSpeed() {
        return shooterAtSpeed;
    }

    /** Current flywheel velocity in encoder ticks/sec (useful for Driver Station telemetry). */
    public double getShooterVelocityTps() {
        return hiveShooter.getVelocity();
    }

    /** Target flywheel velocity in encoder ticks/sec set by {@code operatorPad.right_trigger}. */
    public double getTargetShooterVelocityTps() {
        return targetShooterVelocityTps;
    }
}
