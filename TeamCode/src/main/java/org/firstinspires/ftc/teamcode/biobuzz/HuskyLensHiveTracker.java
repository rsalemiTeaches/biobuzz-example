package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * HuskyLensHiveTracker
 * ====================
 * Wraps the DFRobot Gravity HUSKYLENS (SEN0305) I2C AI Vision Sensor in {@code TAG_RECOGNITION}
 * mode to aim BumbleBot's fixed shooter, adjust shooting distance, and compute flywheel power.
 *
 * BIOBUZZ APRILTAG LAYOUT (Competition Manual Section 9.9, Figures 9-15 to 9-17):
 * -------------------------------------------------------------------------------
 * Each HIVE CELL has a cluster of FOUR 3.25 in. (8.25 cm) 36h11 AprilTags on its bottom face:
 *   - Red Far (Scoring-side) CELL (Tile C4): Official AprilTag IDs 30, 31, 32, 33
 *   - Red Audience-side CELL      (Tile C3): Official AprilTag IDs 34, 35, 36, 37
 *   - Blue Audience-side CELL     (Tile D3): Official AprilTag IDs 38, 39, 40, 41
 *   - Blue Far (Scoring-side) CELL(Tile D4): Official AprilTag IDs 42, 43, 44, 45
 *
 * IMPORTANT HUSKYLENS HARDWARE DETAIL FOR STUDENTS:
 * -------------------------------------------------
 * Unlike a USB Webcam using the FTC VisionPortal (which reads raw 36h11 tag IDs 30..45 directly),
 * the HuskyLens SEN0305 assigns sequential "Learned IDs" (1, 2, 3, ...) in the order you train tags
 * using the physical Learn button on the sensor!
 *
 * For our fictional BumbleBot calibration on the Red Alliance:
 *   - Learned IDs 1, 2, 3, 4  ---> Trained on Red Audience CELL tags (official IDs 34, 35, 36, 37)
 *   - Learned IDs 5, 6, 7, 8  ---> Trained on Red Far CELL tags      (official IDs 30, 31, 32, 33)
 *
 * HOW 2D BOUNDING BOXES DRIVE POSITIONING & SHOOTER POWER:
 * --------------------------------------------------------
 * HuskyLens outputs 2D detection boxes on a 320 x 240 pixel screen (center X = 160, center Y = 120):
 *   1. AIMING (Turn):    If the cluster's average X is right of 160, turn clockwise; if left, turn CCW.
 *   2. RANGING (Drive):  Because every BIOBUZZ AprilTag is physically 3.25 in. wide, its apparent
 *                        pixel width on screen tells us how far away the HIVE CELL is!
 *                        Smaller pixel width = farther away (drive forward); larger = closer (back up).
 *   3. SHOOTER POWER:    Once reasonably close to our shooting zone, we interpolate shooter flywheel
 *                        trigger power (0.0..1.0) directly from apparent tag width so slightly farther
 *                        shots automatically get slightly higher flywheel RPM.
 */
public class HuskyLensHiveTracker {

    /** Identifies which of the two Red HIVE CELLS is currently tilted UPWARD and ready to score. */
    public enum RedHiveCellTarget {
        /**
         * Tile C3 (Audience side). Starts the match tilted UPWARD with 3 pre-staged Red NECTAR
         * (Manual Section 10.3.1, Figure 10-2). Trained into HuskyLens Learned IDs 1..4 (Tags 34..37).
         */
        RED_AUDIENCE_CELL(1, 4, "Red Audience CELL (Tags 34-37)"),

        /**
         * Tile C4 (Far/Scoring side). Starts tilted DOWNWARD, then swings UPWARD after HIVE Tip #1!
         * Trained into HuskyLens Learned IDs 5..8 (Tags 30..33).
         */
        RED_FAR_CELL(5, 8, "Red Far CELL (Tags 30-33)");

        public final int minLearnedId;
        public final int maxLearnedId;
        public final String label;

        RedHiveCellTarget(int minLearnedId, int maxLearnedId, String label) {
            this.minLearnedId = minLearnedId;
            this.maxLearnedId = maxLearnedId;
            this.label = label;
        }

        public boolean matchesLearnedId(int learnedId) {
            return learnedId >= minLearnedId && learnedId <= maxLearnedId;
        }
    }

    // --- HuskyLens Screen Geometry (Fixed by SEN0305 Firmware: 320 x 240 pixels) ---
    public static final int SCREEN_WIDTH_PX  = 320;
    public static final int SCREEN_HEIGHT_PX = 240;

    // Slight horizontal offset Option: 160 is dead-center of the lens. Adjust if lens is mounted
    // slightly left or right of BumbleBot's fixed shooter centerline.
    private static final double TARGET_CENTER_X_PX = 160.0;

    // Apparent pixel width of a 3.25 in. AprilTag at BumbleBot's sweet-spot shooting distance (~42 in.)
    private static final double SWEET_SPOT_TAG_WIDTH_PX = 30.0;

    // Alignment tolerances for declaring "locked on and ready to fire"
    private static final double AIM_TOLERANCE_PX   = 10.0;  // +/- 10 pixels horizontally
    private static final double RANGE_TOLERANCE_PX = 5.0;   // +/- 5 pixels of apparent tag width

    // Proportional gains converting pixel error into virtual gamepad stick commands
    private static final double KP_TURN_PER_PX    = 0.0085; // Pixel X error -> right_stick_x
    private static final double KP_FORWARD_PER_PX = 0.035;  // Tag width error -> forward stick
    private static final double MAX_VISION_TURN   = 0.45;
    private static final double MAX_VISION_DRIVE  = 0.40;

    // Shooter power calibration table (apparent tag width in px -> Gamepad 2 right_trigger 0.0..1.0)
    // Larger tag on screen = closer to HIVE = gentler shot; smaller tag = farther = harder shot.
    private static final double CLOSE_TAG_WIDTH_PX   = 42.0; // Very close (~28 in.)
    private static final double FAR_TAG_WIDTH_PX     = 18.0; // Farther back (~65 in.)
    private static final float  POWER_AT_CLOSE_RANGE = 0.62f;
    private static final float  POWER_AT_FAR_RANGE   = 0.88f;
    public  static final float  DEFAULT_PRE_SPIN_PWR = 0.74f; // Safe mid-range pre-spin before lock

    // --- Hardware & Latest Observation State ---
    private HuskyLens huskyLens;
    private boolean sensorOnline = false;

    private int visibleMatchingTagCount = 0;
    private double clusterCenterXPx = TARGET_CENTER_X_PX;
    private double clusterCenterYPx = 120.0;
    private double avgTagWidthPx = SWEET_SPOT_TAG_WIDTH_PX;

    /**
     * Connects to the HuskyLens over I2C (configured in the Robot Controller as {@code "huskylens"})
     * and switches it into AprilTag recognition mode.
     */
    public boolean init(HardwareMap hardwareMap) {
        huskyLens = hardwareMap.get(HuskyLens.class, "huskylens");
        sensorOnline = huskyLens.knock();
        if (sensorOnline) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
        }
        return sensorOnline;
    }

    /**
     * Polls the HuskyLens over I2C and averages all currently visible tags belonging to the
     * requested Red HIVE CELL cluster.
     *
     * WHY AVERAGE THE CLUSTER?
     * Each CELL bottom sticker holds 4 AprilTags side-by-side. Even if 1 or 2 tags are partially
     * occluded by the HIVE frame, averaging whichever tags from that CELL are visible gives a smooth,
     * reliable aim point toward the CELL opening.
     *
     * @param targetCell Which Red HIVE CELL we want to aim at (Audience CELL vs. Far CELL).
     * @return true if at least one tag from {@code targetCell} was detected in this frame.
     */
    public boolean update(RedHiveCellTarget targetCell) {
        visibleMatchingTagCount = 0;
        if (huskyLens == null) {
            return false;
        }

        HuskyLens.Block[] blocks = huskyLens.blocks();
        if (blocks == null || blocks.length == 0) {
            return false;
        }

        double sumX = 0.0;
        double sumY = 0.0;
        double sumWidth = 0.0;

        for (HuskyLens.Block block : blocks) {
            if (targetCell.matchesLearnedId(block.id)) {
                sumX += block.x;
                sumY += block.y;
                sumWidth += block.width;
                visibleMatchingTagCount++;
            }
        }

        if (visibleMatchingTagCount == 0) {
            return false;
        }

        clusterCenterXPx = sumX / visibleMatchingTagCount;
        clusterCenterYPx = sumY / visibleMatchingTagCount;
        avgTagWidthPx    = sumWidth / visibleMatchingTagCount;
        return true;
    }

    /** True if the most recent {@link #update(RedHiveCellTarget)} saw at least one matching tag. */
    public boolean hasTarget() {
        return visibleMatchingTagCount > 0;
    }

    /**
     * Computes virtual {@code driverPad.right_stick_x} rotation command (+ = turn right/CW, - = left/CCW)
     * to center BumbleBot's fixed shooter on the active HIVE CELL cluster.
     */
    public double computeTurnCommand() {
        if (!hasTarget()) {
            return 0.0;
        }
        double errorXPx = clusterCenterXPx - TARGET_CENTER_X_PX;
        if (Math.abs(errorXPx) <= 2.0) {
            return 0.0; // Small deadband prevents motor chatter when dead-on
        }
        return Range.clip(errorXPx * KP_TURN_PER_PX, -MAX_VISION_TURN, MAX_VISION_TURN);
    }

    /**
     * Computes virtual forward drive command (+ = drive closer to HIVE, - = back away from HIVE)
     * so BumbleBot settles at the sweet-spot distance for its fixed-angle shooter hood.
     */
    public double computeForwardRangeCommand() {
        if (!hasTarget()) {
            return 0.0;
        }
        // Positive widthError means the tag looks SMALLER than desired -> we are too far -> drive forward (+)
        double widthErrorPx = SWEET_SPOT_TAG_WIDTH_PX - avgTagWidthPx;
        if (Math.abs(widthErrorPx) <= 1.5) {
            return 0.0;
        }
        return Range.clip(widthErrorPx * KP_FORWARD_PER_PX, -MAX_VISION_DRIVE, MAX_VISION_DRIVE);
    }

    /**
     * Computes Gamepad 2 {@code right_trigger} [0.0 .. 1.0] shooter flywheel power based on how large
     * the 3.25 in. AprilTags appear in the HuskyLens frame.
     *
     * If no tag is currently visible, falls back to {@link #DEFAULT_PRE_SPIN_PWR} so the flywheel
     * stays spun up and ready.
     */
    public float computeShooterTriggerPower() {
        if (!hasTarget()) {
            return DEFAULT_PRE_SPIN_PWR;
        }
        // Normalize where avgTagWidthPx sits between FAR_TAG_WIDTH_PX (0.0) and CLOSE_TAG_WIDTH_PX (1.0)
        double closenessFraction = (avgTagWidthPx - FAR_TAG_WIDTH_PX)
                / (CLOSE_TAG_WIDTH_PX - FAR_TAG_WIDTH_PX);
        closenessFraction = Range.clip(closenessFraction, 0.0, 1.0);

        // Linearly interpolate between FAR power (higher) and CLOSE power (lower)
        double power = POWER_AT_FAR_RANGE
                - closenessFraction * (POWER_AT_FAR_RANGE - POWER_AT_CLOSE_RANGE);
        return (float) Range.clip(power, 0.0, 1.0);
    }

    /**
     * Returns true when BumbleBot sees the target CELL, is aimed horizontally within tolerance,
     * and is positioned within shooting-range tolerance.
     */
    public boolean isAlignedAndInRange() {
        if (!hasTarget()) {
            return false;
        }
        boolean aimed   = Math.abs(clusterCenterXPx - TARGET_CENTER_X_PX) <= AIM_TOLERANCE_PX;
        boolean inRange = Math.abs(SWEET_SPOT_TAG_WIDTH_PX - avgTagWidthPx) <= RANGE_TOLERANCE_PX;
        return aimed && inRange;
    }

    // --- Telemetry Getters for Teaching & Debugging ---
    public boolean isSensorOnline()         { return sensorOnline; }
    public int getVisibleMatchingTagCount() { return visibleMatchingTagCount; }
    public double getClusterCenterXPx()     { return clusterCenterXPx; }
    public double getClusterCenterYPx()     { return clusterCenterYPx; }
    public double getAvgTagWidthPx()        { return avgTagWidthPx; }
}
