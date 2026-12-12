package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * VirtualGamepad
 * ==============
 * Hardware-free snapshot holding the 7 fields that represent BumbleBot's 8 active GP1/GP2 channels:
 *   - GP1 (Driver):   left_stick_y, left_stick_x, right_stick_x, left_bumper (50% precision)
 *   - GP2 (Operator): right_bumper (intake in), left_bumper (intake out), right_trigger (shooter), a (fire)
 *
 * Sign conventions match physical FTC Gamepads:
 *   - {@code left_stick_y}:  -1.0 = full forward, +1.0 = full reverse (FTC inverted Y!)
 *   - {@code left_stick_x}:  -1.0 = strafe left,  +1.0 = strafe right
 *   - {@code right_stick_x}: -1.0 = turn CCW/left, +1.0 = turn CW/right
 *
 * Notice this class has zero FTC SDK imports so it compiles cleanly on any JVM for SIL testing.
 */
public class VirtualGamepad {

    public float left_stick_x = 0.0f;
    public float left_stick_y = 0.0f;
    public float right_stick_x = 0.0f;
    public float right_trigger = 0.0f;

    public boolean a = false;
    public boolean left_bumper = false;
    public boolean right_bumper = false;

    /** Resets all sticks, triggers, and buttons to neutral so commands never stick across loops. */
    public void reset() {
        left_stick_x = 0.0f;
        left_stick_y = 0.0f;
        right_stick_x = 0.0f;
        right_trigger = 0.0f;
        a = false;
        left_bumper = false;
        right_bumper = false;
    }

    /**
     * Autonomous helper using natural robot signs (converting {@code forward} to FTC's -Y axis).
     *
     * @param forward     +1.0 = full forward, -1.0 = full reverse
     * @param strafeRight +1.0 = strafe right, -1.0 = strafe left
     * @param turnCw      +1.0 = rotate CW (right), -1.0 = rotate CCW (left)
     */
    public void setDriveCommand(double forward, double strafeRight, double turnCw) {
        this.left_stick_y  = (float) clip(-forward, -1.0, 1.0);
        this.left_stick_x  = (float) clip(strafeRight, -1.0, 1.0);
        this.right_stick_x = (float) clip(turnCw, -1.0, 1.0);
    }

    private static double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
