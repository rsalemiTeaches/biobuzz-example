package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/**
 * BumbleBotHardware
 * =================
 * FTC Hardware Abstraction Layer (HAL) for fictional BumbleBot. Separates REV Hub I/O from the
 * hardware-free {@link BumbleBotSimulinkTeleop} controller using a strict Sense -> Compute -> Actuate
 * loop with {@link LynxModule.BulkCachingMode#MANUAL} bulk reads.
 *
 * RULE COMPLIANCE NOTES (BIOBUZZ TU13):
 * -------------------------------------
 *   - Rules R701.C & R503: 6 DC motors require 1 REV Control Hub + 1 REV Expansion Hub (8 motors max).
 *   - Rule G304.H: Do NOT call {@code pollenFeeder.setPosition(...)} inside {@code init()}, so the
 *     robot remains completely motionless after initialization completes.
 */
public class BumbleBotHardware {

    // Fictional BumbleBot drivetrain geometry (replace with your real robot's measurements!)
    private static final double WHEEL_DIAMETER_INCHES = 3.78;
    private static final double TICKS_PER_MOTOR_REV   = 537.7;
    private static final double TICKS_PER_INCH        =
            TICKS_PER_MOTOR_REV / (Math.PI * WHEEL_DIAMETER_INCHES);
    private static final double STRAFE_SLIP_FACTOR    = 1.12;

    private List<LynxModule> allHubs;
    private DcMotorEx frontLeftDrive;
    private DcMotorEx frontRightDrive;
    private DcMotorEx backLeftDrive;
    private DcMotorEx backRightDrive;
    private DcMotor   pollenIntake;
    private DcMotorEx hiveShooter;
    private Servo     pollenFeeder;
    private IMU       imu;
    private boolean   imuOnline = false;

    // Single-cycle cached sensor readings (populated once per loop in readSensors())
    private int flPos, frPos, blPos, brPos;
    private int flZero, frZero, blZero, brZero;
    private double cachedShooterVelocityTps = 0.0;
    private double cachedHeadingDeg         = 0.0;

    /** Copies live state from an FTC {@link Gamepad} into a hardware-free {@link VirtualGamepad}. */
    public static void copyGamepad(Gamepad physical, VirtualGamepad virtual) {
        if (physical == null) {
            virtual.reset();
            return;
        }
        virtual.left_stick_x  = physical.left_stick_x;
        virtual.left_stick_y  = physical.left_stick_y;
        virtual.right_stick_x = physical.right_stick_x;
        virtual.right_trigger = physical.right_trigger;
        virtual.a             = physical.a;
        virtual.left_bumper   = physical.left_bumper;
        virtual.right_bumper  = physical.right_bumper;
    }

    /** Binds all devices from the FTC {@link HardwareMap} and leaves every actuator motionless. */
    public void init(HardwareMap hardwareMap) {
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        frontLeftDrive  = hardwareMap.get(DcMotorEx.class, "fl_drive");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "fr_drive");
        backLeftDrive   = hardwareMap.get(DcMotorEx.class, "bl_drive");
        backRightDrive  = hardwareMap.get(DcMotorEx.class, "br_drive");
        pollenIntake    = hardwareMap.get(DcMotor.class, "pollen_intake");
        hiveShooter     = hardwareMap.get(DcMotorEx.class, "hive_shooter");
        pollenFeeder    = hardwareMap.get(Servo.class, "pollen_feeder");

        frontLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        backRightDrive.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx drive : new DcMotorEx[]{frontLeftDrive, frontRightDrive, backLeftDrive, backRightDrive}) {
            drive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            drive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // Note for students: RUN_WITHOUT_ENCODER means open-loop power; getCurrentPosition() STILL reads ticks!
            drive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        pollenIntake.setDirection(DcMotorSimple.Direction.FORWARD);
        pollenIntake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        pollenIntake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Shooter uses FLOAT + RUN_WITHOUT_ENCODER so it coasts freely when idle while Simulink runs PI+FF
        hiveShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        hiveShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        hiveShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class, "imu");
        imuOnline = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        )));
        if (imuOnline) {
            imu.resetYaw();
        }

        stopMotorsOnly();
        readSensors();
        resetDriveMeasurement();
    }

    /**
     * SENSE step: clears manual bulk cache on all hubs once, then caches encoders, shooter velocity,
     * and IMU yaw for the rest of this control tick.
     */
    public void readSensors() {
        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
        flPos = frontLeftDrive.getCurrentPosition();
        frPos = frontRightDrive.getCurrentPosition();
        blPos = backLeftDrive.getCurrentPosition();
        brPos = backRightDrive.getCurrentPosition();
        cachedShooterVelocityTps = hiveShooter.getVelocity();
        cachedHeadingDeg = imuOnline
                ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES)
                : 0.0;
    }

    /** ACTUATE step: writes the Simulink {@code ExtY} outputs to BumbleBot's motors and servo. */
    public void applyOutputs(BumbleBotSimulinkTeleop.ExtY y) {
        frontLeftDrive.setPower(y.flPower);
        frontRightDrive.setPower(y.frPower);
        backLeftDrive.setPower(y.blPower);
        backRightDrive.setPower(y.brPower);
        pollenIntake.setPower(y.intakePower);

        hiveShooter.setPower(y.shooterCoast ? 0.0 : y.shooterMotorPower);

        // Only command the servo when enabled (never push a new servo position after match end: G403/G404)
        if (y.commandFeeder) {
            pollenFeeder.setPosition(y.feederServoPosition);
        }
    }

    /** Commands 0.0 power on all 6 motors without touching servos (safe for Rules G403 & G404). */
    public void stopMotorsOnly() {
        frontLeftDrive.setPower(0.0);
        frontRightDrive.setPower(0.0);
        backLeftDrive.setPower(0.0);
        backRightDrive.setPower(0.0);
        pollenIntake.setPower(0.0);
        hiveShooter.setPower(0.0);
    }

    /** Zeroes relative encoder offsets before starting a new Autonomous drive leg. */
    public void resetDriveMeasurement() {
        flZero = flPos;
        frZero = frPos;
        blZero = blPos;
        brZero = brPos;
    }

    /** Resets IMU yaw to 0.0 deg right after {@code waitForStart()} to clear pre-match INIT drift. */
    public void resetHeading() {
        if (imuOnline) {
            imu.resetYaw();
        }
        cachedHeadingDeg = 0.0;
    }

    public boolean isImuOnline() {
        return imuOnline;
    }

    public double getForwardInches() {
        double avgTicks = ((flPos - flZero) + (frPos - frZero) + (blPos - blZero) + (brPos - brZero)) / 4.0;
        return avgTicks / TICKS_PER_INCH;
    }

    public double getStrafeRightInches() {
        double strafeTicks = ((flPos - flZero) - (frPos - frZero) - (blPos - blZero) + (brPos - brZero)) / 4.0;
        return strafeTicks / (TICKS_PER_INCH * STRAFE_SLIP_FACTOR);
    }

    /** Cached IMU yaw in degrees (+ = CCW/left, - = CW/right). */
    public double getHeadingDeg() {
        return cachedHeadingDeg;
    }

    /** Cached flywheel velocity in encoder ticks/second. */
    public double getShooterVelocityTps() {
        return cachedShooterVelocityTps;
    }
}
