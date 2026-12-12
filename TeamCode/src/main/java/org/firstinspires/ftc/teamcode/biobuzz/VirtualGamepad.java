package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.Range;

/**
 * VirtualGamepad
 * ==============
 * A lightweight "virtual controller" whose fields match the standard FTC {@link Gamepad}.
 *
 * WHY THIS CLASS EXISTS (Teaching Note):
 * --------------------------------------
 * On our fictional robot ("BumbleBot"), the TeleOp control software was designed in Simulink.
 * During the 2-minute TeleOp period, two human drivers move physical sticks and press buttons
 * on gamepad1 and gamepad2, and Simulink converts those inputs into motor powers, closed-loop
 * shooter speeds, and feeder interlocks.
 *
 * Instead of rewriting all of that motor-control logic from scratch for the 30-second Autonomous
 * period, our Autonomous OpMode acts like a "virtual Drive Team":
 *   1. Read sensors (HuskyLens tags, IMU heading, drive encoders).
 *   2. Set virtual sticks, triggers, and buttons on two VirtualGamepad instances.
 *   3. Pass those two VirtualGamepads into the exact same Simulink step() function used in TeleOp.
 *
 * BUMBLEBOT TWO-GAMEPAD LAYOUT:
 * -----------------------------
 * Gamepad 1 (Driver - Mecanum Chassis):
 *   - left_stick_y  : Forward / Backward drive (-1.0 = full forward, +1.0 = full reverse, matching FTC convention)
 *   - left_stick_x  : Strafe Left / Right      (-1.0 = full left,    +1.0 = full right)
 *   - right_stick_x : Rotate Counter-Clockwise / Clockwise (-1.0 = CCW/left, +1.0 = CW/right)
 *   - left_bumper   : Precision ("slow-mode") drive scaler (50% speed while held)
 *
 * Gamepad 2 (Operator - Intake & Fixed Shooter):
 *   - right_bumper  : Run ground intake INWARD (collect POLLEN from floor / GARDEN / FLOWER bottom)
 *   - left_bumper   : Run ground intake OUTWARD (eject / clear jam; useful to stay <= 4 elements per Rule G407)
 *   - right_trigger : Continuous fixed-shooter flywheel power setpoint (0.0 = off, 1.0 = max RPM)
 *   - a             : Feed / launch POLLEN into the spinning flywheel (Simulink interlock waits for target speed)
 */
public class VirtualGamepad {

    // Analog joysticks: range [-1.0, +1.0]
    // NOTE: Just like a real FTC Gamepad, pushing a stick FORWARD produces a NEGATIVE Y value!
    public float left_stick_x = 0.0f;
    public float left_stick_y = 0.0f;
    public float right_stick_x = 0.0f;
    public float right_stick_y = 0.0f;

    // Analog triggers: range [0.0, +1.0]
    public float left_trigger = 0.0f;
    public float right_trigger = 0.0f;

    // Face buttons
    public boolean a = false;
    public boolean b = false;
    public boolean x = false;
    public boolean y = false;

    // Shoulder bumpers
    public boolean left_bumper = false;
    public boolean right_bumper = false;

    // Directional pad (D-pad)
    public boolean dpad_up = false;
    public boolean dpad_down = false;
    public boolean dpad_left = false;
    public boolean dpad_right = false;

    /**
     * Resets every stick, trigger, and button back to its neutral/released state.
     *
     * Calling reset() at the start of each control loop iteration prevents "sticky" commands
     * where an autonomous step forgets to release a button or zero a joystick.
     */
    public void reset() {
        left_stick_x = 0.0f;
        left_stick_y = 0.0f;
        right_stick_x = 0.0f;
        right_stick_y = 0.0f;

        left_trigger = 0.0f;
        right_trigger = 0.0f;

        a = false;
        b = false;
        x = false;
        y = false;

        left_bumper = false;
        right_bumper = false;

        dpad_up = false;
        dpad_down = false;
        dpad_left = false;
        dpad_right = false;
    }

    /**
     * Convenience helper for Autonomous code so students don't get tripped up by the
     * FTC joystick sign convention (where pushing left_stick_y forward is NEGATIVE).
     *
     * @param forward  +1.0 = full forward, -1.0 = full reverse
     * @param strafe   +1.0 = strafe right, -1.0 = strafe left
     * @param turnCw   +1.0 = rotate clockwise (right), -1.0 = rotate counter-clockwise (left)
     */
    public void setDriveCommand(double forward, double strafe, double turnCw) {
        this.left_stick_y = (float) Range.clip(-forward, -1.0, 1.0);
        this.left_stick_x = (float) Range.clip(strafe, -1.0, 1.0);
        this.right_stick_x = (float) Range.clip(turnCw, -1.0, 1.0);
    }

    /**
     * Copies the live state of a physical FTC {@link Gamepad} into this VirtualGamepad.
     * Used during TeleOp so human drivers run through the exact same Simulink interface as Auto.
     *
     * @param physical The physical gamepad1 or gamepad2 object provided by the FTC SDK.
     */
    public void copyFromPhysicalGamepad(Gamepad physical) {
        if (physical == null) {
            reset();
            return;
        }
        this.left_stick_x = physical.left_stick_x;
        this.left_stick_y = physical.left_stick_y;
        this.right_stick_x = physical.right_stick_x;
        this.right_stick_y = physical.right_stick_y;

        this.left_trigger = physical.left_trigger;
        this.right_trigger = physical.right_trigger;

        this.a = physical.a;
        this.b = physical.b;
        this.x = physical.x;
        this.y = physical.y;

        this.left_bumper = physical.left_bumper;
        this.right_bumper = physical.right_bumper;

        this.dpad_up = physical.dpad_up;
        this.dpad_down = physical.dpad_down;
        this.dpad_left = physical.dpad_left;
        this.dpad_right = physical.dpad_right;
    }
}
