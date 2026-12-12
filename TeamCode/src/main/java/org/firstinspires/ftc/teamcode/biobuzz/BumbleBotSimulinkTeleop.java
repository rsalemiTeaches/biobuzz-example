package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * BumbleBotSimulinkTeleop
 * =======================
 * Pure, hardware-free Java controller following the MathWorks Embedded Coder fixed-step pattern
 * ({@code initialize()}, {@code step(ExtU, ExtY)}, {@code terminate()}, {@code Ts = 0.02 s}).
 * Neither this class nor {@link VirtualGamepad} imports any FTC SDK packages, so you can compile
 * and run Software-in-the-Loop (SIL) unit tests on any desktop JVM without Android dependencies.
 *
 * REAL MATHWORKS SIMULINK -> FTC DEPLOYMENT WORKFLOWS:
 * ----------------------------------------------------
 * MathWorks does not ship a dedicated FTC Control Hub target (the "Simulink Support Package for
 * Android Devices" builds standalone phone apps rather than FtcRobotController OpModes). Teams use:
 *   A. Embedded Coder C/C++ + JNI: Generate hardware-free C/C++ ({@code ert.tlc}, FixedStep=0.02s)
 *      exposing {@code model_initialize()}, {@code model_step()}, {@code model_terminate()}, and
 *      {@code ExtU}/{@code ExtY} structs; compile into a {@code .so} via Android NDK/CMake and call
 *      it from Java via {@code System.loadLibrary(...)}.
 *   B. Offline MBD + Manual Java Port: Tune and simulate your controller in MATLAB/Simulink, then
 *      port the verified discrete equations into a hardware-free Java class with this same contract.
 *
 * COMPETITION WI-FI COMPLIANCE (BIOBUZZ Rule R704.D):
 * --------------------------------------------------
 * Never use Simulink External Mode (live TCP/IP tuning over Wi-Fi) during an FTC match; external
 * streaming services on the Robot Controller Wi-Fi network are prohibited under Rule R704.D.
 */
public class BumbleBotSimulinkTeleop {

    public static final double SAMPLE_TIME_SEC = FixedStepPacer.SAMPLE_TIME_SEC; // 0.02 s (50 Hz)

    // --- Discrete Flywheel PI + Feedforward Constants ---
    public static final double SHOOTER_MAX_TPS         = 2400.0;
    public static final double SHOOTER_TOLERANCE_TPS   = 90.0;
    private static final double SHOOTER_MIN_ACTIVE_TPS = 100.0;
    private static final double SHOOTER_KP             = 0.00055;
    private static final double SHOOTER_KI             = 0.00045;
    private static final double INTEGRAL_CLAMP         = 0.25;

    // --- Integer-Tick Feeder Latch Timing (eliminates IEEE-754 float drift) ---
    public static final double FEEDER_RETRACTED_POS   = 0.15;
    public static final double FEEDER_PUSH_POS        = 0.72;
    private static final int   FEEDER_LATCH_TICKS     = 11; // 11 * 0.02 s = 0.22 s push
    private static final int   FEEDER_COOLDOWN_TICKS  = 22; // 22 * 0.02 s = 0.44 s full push+retract cycle

    /** Root Input Bus ({@code ExtU}): populated every tick during the Sense step. */
    public static class ExtU {
        public float   gp1LeftStickX;
        public float   gp1LeftStickY;
        public float   gp1RightStickX;
        public boolean gp1LeftBumper;

        public boolean gp2RightBumper;
        public boolean gp2LeftBumper;
        public float   gp2RightTrigger;
        public boolean gp2ButtonA;

        public double  measuredShooterVelocityTps;
        public boolean enable;

        /** Copies virtual gamepad signals and measured flywheel velocity into the Simulink input bus. */
        public void setFromGamepads(
                VirtualGamepad driver,
                VirtualGamepad operator,
                double measuredShooterVelocityTps,
                boolean enable
        ) {
            this.gp1LeftStickX  = driver.left_stick_x;
            this.gp1LeftStickY  = driver.left_stick_y;
            this.gp1RightStickX = driver.right_stick_x;
            this.gp1LeftBumper  = driver.left_bumper;

            this.gp2RightBumper  = operator.right_bumper;
            this.gp2LeftBumper   = operator.left_bumper;
            this.gp2RightTrigger = operator.right_trigger;
            this.gp2ButtonA      = operator.a;

            this.measuredShooterVelocityTps = measuredShooterVelocityTps;
            this.enable = enable;
        }
    }

    /** Root Output Bus ({@code ExtY}): written to actuators during the Actuate step. */
    public static class ExtY {
        public double  flPower;
        public double  frPower;
        public double  blPower;
        public double  brPower;
        public double  intakePower;
        public double  shooterMotorPower;
        public boolean shooterCoast;
        public boolean commandFeeder;
        public double  feederServoPosition;
        public double  targetShooterVelocityTps;
        public boolean shooterAtSpeed;
        public boolean feederPushActive;
        public boolean feederReady;
    }

    // --- Discrete Internal States (equivalent to Simulink DWork) ---
    private double shooterIntegralTerm = 0.0;
    private int    feederLatchTicksRemaining    = 0;
    private int    feederCooldownTicksRemaining = 0;

    /** Equivalent to {@code model_initialize()}: zeroes all discrete controller states. */
    public void initialize() {
        resetStates();
    }

    /**
     * Equivalent to {@code model_step()}: executes one deterministic 20 ms discrete control step.
     *
     * @param u Input signals ({@code ExtU}) sampled before this step
     * @param y Output commands ({@code ExtY}) to apply to motors/servos after this step
     */
    public void step(ExtU u, ExtY y) {
        if (!u.enable) {
            zeroOutputs(y);
            resetStates();
            return;
        }

        // 1. Mecanum Wheel Mixing (GP1)
        double speedScale = u.gp1LeftBumper ? 0.50 : 1.00;
        double forward = -u.gp1LeftStickY * speedScale;
        double strafe  =  u.gp1LeftStickX * speedScale;
        double turn    =  u.gp1RightStickX * speedScale;

        double fl = forward + strafe + turn;
        double fr = forward - strafe - turn;
        double bl = forward - strafe + turn;
        double br = forward + strafe - turn;

        double maxMag = Math.max(1.0,
                Math.max(Math.abs(fl), Math.max(Math.abs(fr), Math.max(Math.abs(bl), Math.abs(br)))));
        y.flPower = fl / maxMag;
        y.frPower = fr / maxMag;
        y.blPower = bl / maxMag;
        y.brPower = br / maxMag;

        // 2. Ground Intake (GP2 Bumpers)
        if (u.gp2RightBumper) {
            y.intakePower = 1.0;
        } else if (u.gp2LeftBumper) {
            y.intakePower = -0.85;
        } else {
            y.intakePower = 0.0;
        }

        // 3. Discrete Flywheel PI + Feedforward Velocity Controller w/ Conditional Anti-Windup
        double trigger = clip(u.gp2RightTrigger, 0.0, 1.0);
        double targetTps = trigger * SHOOTER_MAX_TPS;
        y.targetShooterVelocityTps = targetTps;

        if (targetTps < SHOOTER_MIN_ACTIVE_TPS) {
            shooterIntegralTerm = 0.0;
            y.shooterMotorPower = 0.0;
            y.shooterCoast = true;
            y.shooterAtSpeed = false;
        } else {
            double errorTps = targetTps - u.measuredShooterVelocityTps;
            double feedforward = targetTps / SHOOTER_MAX_TPS;
            double unsatOutput = feedforward + (SHOOTER_KP * errorTps) + shooterIntegralTerm;

            // Only integrate when not saturated in the same direction as the error (anti-windup)
            boolean satHigh = (unsatOutput >= 1.0) && (errorTps > 0.0);
            boolean satLow  = (unsatOutput <= 0.0) && (errorTps < 0.0);
            if (!satHigh && !satLow) {
                shooterIntegralTerm = clip(
                        shooterIntegralTerm + (SHOOTER_KI * errorTps * SAMPLE_TIME_SEC),
                        -INTEGRAL_CLAMP,
                        INTEGRAL_CLAMP
                );
            }

            y.shooterMotorPower = clip(feedforward + (SHOOTER_KP * errorTps) + shooterIntegralTerm, 0.0, 1.0);
            y.shooterCoast = false;
            y.shooterAtSpeed = Math.abs(errorTps) <= SHOOTER_TOLERANCE_TPS;
        }

        // 4. Integer-Tick Latched Feeder Safety Interlock (GP2 Button A)
        if (feederLatchTicksRemaining > 0) {
            feederLatchTicksRemaining--;
        }
        if (feederCooldownTicksRemaining > 0) {
            feederCooldownTicksRemaining--;
        }

        if (u.gp2ButtonA && y.shooterAtSpeed
                && feederLatchTicksRemaining == 0 && feederCooldownTicksRemaining == 0) {
            feederLatchTicksRemaining    = FEEDER_LATCH_TICKS;
            feederCooldownTicksRemaining = FEEDER_COOLDOWN_TICKS;
        }

        y.commandFeeder       = true;
        y.feederPushActive    = (feederLatchTicksRemaining > 0);
        y.feederReady         = (feederCooldownTicksRemaining == 0);
        y.feederServoPosition = y.feederPushActive ? FEEDER_PUSH_POS : FEEDER_RETRACTED_POS;
    }

    /** Equivalent to {@code model_terminate()}: cleans up discrete state (or native JNI memory). */
    public void terminate() {
        resetStates();
    }

    private void resetStates() {
        shooterIntegralTerm = 0.0;
        feederLatchTicksRemaining = 0;
        feederCooldownTicksRemaining = 0;
    }

    private static void zeroOutputs(ExtY y) {
        y.flPower = 0.0;
        y.frPower = 0.0;
        y.blPower = 0.0;
        y.brPower = 0.0;
        y.intakePower = 0.0;
        y.shooterMotorPower = 0.0;
        y.shooterCoast = true;
        y.commandFeeder = false;
        y.feederServoPosition = FEEDER_RETRACTED_POS;
        y.targetShooterVelocityTps = 0.0;
        y.shooterAtSpeed = false;
        y.feederPushActive = false;
        y.feederReady = false;
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
