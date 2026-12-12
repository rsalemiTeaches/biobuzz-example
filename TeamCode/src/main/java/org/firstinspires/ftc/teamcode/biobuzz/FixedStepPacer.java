package org.firstinspires.ftc.teamcode.biobuzz;

/**
 * FixedStepPacer
 * ==============
 * Enforces deterministic 50 Hz (Ts = 0.02 s / 20 ms) fixed-step execution for Simulink discrete
 * blocks. Reports both active loop work time ({@link #getLastWorkMs()}, which should stay under
 * 20 ms) and total cycle period ({@link #getLastCycleMs()}, which is ~20 ms including sleep).
 */
public class FixedStepPacer {

    public static final double SAMPLE_TIME_SEC = 0.02;
    public static final long   STEP_PERIOD_NS  = 20_000_000L;

    private long lastLoopStartNs = 0L;
    private long nextTickNs      = 0L;
    private double lastWorkMs    = 0.0;
    private double lastCycleMs   = 20.0;
    private int overrunCount     = 0;

    /** Resets phase timing immediately before entering the control loop. */
    public void reset() {
        long now = System.nanoTime();
        lastLoopStartNs = now;
        nextTickNs      = now + STEP_PERIOD_NS;
        lastWorkMs      = 0.0;
        lastCycleMs     = 0.0;
        overrunCount    = 0;
    }

    /**
     * Sleeps the remaining portion of the 20 ms step period, or records an overrun and
     * re-synchronizes {@code nextTickNs} if active loop work took longer than 20 ms.
     */
    public void waitForNextStep() {
        long now = System.nanoTime();
        lastWorkMs = (now - lastLoopStartNs) / 1_000_000.0;

        long remainingNs = nextTickNs - now;
        if (remainingNs > 0L) {
            long sleepMs = remainingNs / 1_000_000L;
            int  sleepNs = (int) (remainingNs % 1_000_000L);
            try {
                Thread.sleep(sleepMs, sleepNs);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
            }
            long wokeNs = System.nanoTime();
            lastCycleMs     = (wokeNs - lastLoopStartNs) / 1_000_000.0;
            lastLoopStartNs = wokeNs;
            nextTickNs     += STEP_PERIOD_NS;
        } else {
            // Cycle overran 20 ms: re-sync phase so we don't burst catch-up discrete ticks
            overrunCount++;
            lastCycleMs     = lastWorkMs;
            lastLoopStartNs = now;
            nextTickNs      = now + STEP_PERIOD_NS;
        }
    }

    /** Active Sense+Compute+Actuate work duration in ms (healthy loops stay well below 20.0 ms). */
    public double getLastWorkMs() {
        return lastWorkMs;
    }

    /** Total wall-clock cycle period in ms including sleep (~20.0 ms at 50 Hz). */
    public double getLastCycleMs() {
        return lastCycleMs;
    }

    public int getOverrunCount() {
        return overrunCount;
    }
}
