package org.firstinspires.ftc.teamcode.biobuzz;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.internal.system.Deadline;

import java.util.concurrent.TimeUnit;

/**
 * HuskyLensHiveTracker
 * ====================
 * Wraps the DFRobot Gravity HUSKYLENS (SEN0305) in {@code TAG_RECOGNITION} mode (legal per
 * BIOBUZZ Rule R702 Example 5). Averages the 4-tag AprilTag cluster on each HIVE CELL bottom face
 * (Manual Section 9.9, Figures 9-15 to 9-17) to compute turn, forward range, and shooter power.
 *
 * IMPORTANT: HuskyLens assigns sequential Learned IDs (1..8) in training order, NOT raw IDs 30..45:
 *   - Learned IDs 1..4 -> Red Audience CELL (Tile C3, official AprilTags 34, 35, 36, 37)
 *   - Learned IDs 5..8 -> Red Far CELL      (Tile C4, official AprilTags 30, 31, 32, 33)
 */
public class HuskyLensHiveTracker {

    public enum RedHiveCellTarget {
        /** Tile C3: starts UP with 3 Red NECTAR (Learned IDs 1..4 = Tags 34..37). */
        RED_AUDIENCE_CELL(1, 4, "Red Audience CELL (Tags 34-37)"),
        /** Tile C4: starts DOWN, swings UP after Tip #1 (Learned IDs 5..8 = Tags 30..33). */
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

    // SEN0305 screen size (320 x 240 px) and I2C rate limit (~30 Hz so we don't starve the 50 Hz loop)
    public static final int SCREEN_WIDTH_PX  = 320;
    public static final int SCREEN_HEIGHT_PX = 240;
    private static final int READ_PERIOD_MS  = 33;

    private static final double TARGET_CENTER_X_PX      = 160.0;
    private static final double SWEET_SPOT_TAG_WIDTH_PX = 30.0; // ~42 in. shooting distance
    private static final double AIM_TOLERANCE_PX        = 10.0;
    private static final double RANGE_TOLERANCE_PX      = 5.0;

    // Example intuition: 50 px off center * 0.0085 = 0.425 turn power; clamped to [MIN, MAX] outside deadband
    private static final double KP_TURN_PER_PX    = 0.0085;
    private static final double KP_FORWARD_PER_PX = 0.035;
    private static final double MIN_VISION_TURN   = 0.14;
    private static final double MAX_VISION_TURN   = 0.45;
    private static final double MIN_VISION_DRIVE  = 0.14;
    private static final double MAX_VISION_DRIVE  = 0.40;

    // Linear shooter power calibration: 18 px (far) -> 0.88 | 30 px (sweet spot) -> 0.75 | 42 px (close) -> 0.62
    private static final double CLOSE_TAG_WIDTH_PX   = 42.0;
    private static final double FAR_TAG_WIDTH_PX     = 18.0;
    private static final float  POWER_AT_CLOSE_RANGE = 0.62f;
    private static final float  POWER_AT_FAR_RANGE   = 0.88f;
    public  static final float  DEFAULT_PRE_SPIN_PWR = 0.75f;

    private HuskyLens huskyLens;
    private boolean sensorOnline = false;
    private final Deadline readDeadline = new Deadline(READ_PERIOD_MS, TimeUnit.MILLISECONDS);
    private RedHiveCellTarget lastPolledTarget = null;

    private int visibleMatchingTagCount = 0;
    private double clusterCenterXPx = TARGET_CENTER_X_PX;
    private double clusterCenterYPx = 120.0;
    private double avgTagWidthPx    = SWEET_SPOT_TAG_WIDTH_PX;

    /** Connects safely via {@code tryGet}; returns false without throwing if absent or offline. */
    public boolean init(HardwareMap hardwareMap) {
        huskyLens = hardwareMap.tryGet(HuskyLens.class, "huskylens");
        if (huskyLens == null) {
            sensorOnline = false;
            return false;
        }
        sensorOnline = huskyLens.knock();
        if (sensorOnline) {
            huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
            readDeadline.reset();
        }
        clearObservation();
        return sensorOnline;
    }

    /**
     * Updates target cluster metrics (throttled to ~30 Hz over I2C). Returns cached observation on
     * intermediate 50 Hz ticks, or clears and re-polls immediately if {@code targetCell} changed.
     */
    public boolean update(RedHiveCellTarget targetCell) {
        if (targetCell == null || huskyLens == null || !sensorOnline) {
            clearObservation();
            return false;
        }
        boolean targetChanged = (targetCell != lastPolledTarget);
        if (!targetChanged && !readDeadline.hasExpired()) {
            return hasTarget();
        }
        if (targetChanged) {
            clearObservation();
        }

        lastPolledTarget = targetCell;
        readDeadline.reset();

        HuskyLens.Block[] blocks = huskyLens.blocks();
        if (blocks == null || blocks.length == 0) {
            clearObservation();
            return false;
        }

        double sumX = 0.0;
        double sumY = 0.0;
        double sumWidth = 0.0;
        int count = 0;

        for (HuskyLens.Block block : blocks) {
            if (targetCell.matchesLearnedId(block.id)) {
                sumX += block.x;
                sumY += block.y;
                sumWidth += block.width;
                count++;
            }
        }

        if (count == 0) {
            clearObservation();
            return false;
        }

        visibleMatchingTagCount = count;
        clusterCenterXPx = sumX / count;
        clusterCenterYPx = sumY / count;
        avgTagWidthPx    = sumWidth / count;
        return true;
    }

    public boolean hasTarget() {
        return visibleMatchingTagCount > 0;
    }

    /** Computes virtual {@code right_stick_x} (+ = CW/right) with friction floor outside deadband. */
    public double computeTurnCommand() {
        if (!hasTarget()) {
            return 0.0;
        }
        double errorXPx = clusterCenterXPx - TARGET_CENTER_X_PX;
        if (Math.abs(errorXPx) <= 2.0) {
            return 0.0;
        }
        double cmd = Range.clip(errorXPx * KP_TURN_PER_PX, -MAX_VISION_TURN, MAX_VISION_TURN);
        if (Math.abs(cmd) < MIN_VISION_TURN) {
            cmd = Math.copySign(MIN_VISION_TURN, cmd);
        }
        return cmd;
    }

    /** Computes virtual forward drive command (+ = closer to HIVE) with friction floor. */
    public double computeForwardRangeCommand() {
        if (!hasTarget()) {
            return 0.0;
        }
        double widthErrorPx = SWEET_SPOT_TAG_WIDTH_PX - avgTagWidthPx;
        if (Math.abs(widthErrorPx) <= 1.5) {
            return 0.0;
        }
        double cmd = Range.clip(widthErrorPx * KP_FORWARD_PER_PX, -MAX_VISION_DRIVE, MAX_VISION_DRIVE);
        if (Math.abs(cmd) < MIN_VISION_DRIVE) {
            cmd = Math.copySign(MIN_VISION_DRIVE, cmd);
        }
        return cmd;
    }

    /** Maps apparent 3.25" AprilTag pixel width to Gamepad 2 {@code right_trigger} [0.0..1.0]. */
    public float computeShooterTriggerPower() {
        if (!hasTarget()) {
            return DEFAULT_PRE_SPIN_PWR;
        }
        double closeness = (avgTagWidthPx - FAR_TAG_WIDTH_PX) / (CLOSE_TAG_WIDTH_PX - FAR_TAG_WIDTH_PX);
        closeness = Range.clip(closeness, 0.0, 1.0);
        double power = POWER_AT_FAR_RANGE - closeness * (POWER_AT_FAR_RANGE - POWER_AT_CLOSE_RANGE);
        return (float) Range.clip(power, 0.0, 1.0);
    }

    public boolean isAlignedAndInRange() {
        if (!hasTarget()) {
            return false;
        }
        boolean aimed   = Math.abs(clusterCenterXPx - TARGET_CENTER_X_PX) <= AIM_TOLERANCE_PX;
        boolean inRange = Math.abs(SWEET_SPOT_TAG_WIDTH_PX - avgTagWidthPx) <= RANGE_TOLERANCE_PX;
        return aimed && inRange;
    }

    private void clearObservation() {
        visibleMatchingTagCount = 0;
        clusterCenterXPx = TARGET_CENTER_X_PX;
        clusterCenterYPx = 120.0;
        avgTagWidthPx    = SWEET_SPOT_TAG_WIDTH_PX;
    }

    public boolean isSensorOnline()         { return sensorOnline; }
    public int getVisibleMatchingTagCount() { return visibleMatchingTagCount; }
    public double getClusterCenterXPx()     { return clusterCenterXPx; }
    public double getClusterCenterYPx()     { return clusterCenterYPx; }
    public double getAvgTagWidthPx()        { return avgTagWidthPx; }
}
