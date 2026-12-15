package frc.robot.Utils;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.Utils.ShotPredictor.Shot;

/**
 * Decides when the indexer/transfer may feed in single-tag mode.
 * <p>
 * The flywheel check is strict on every ball, with no grace: a ball is only fed while the flywheel is
 * within {@link #RPS_TOL} of its target, so no ball leaves slow and falls short. To get a steady stream
 * instead of stop/start, the feed speed has to be slow enough that the flywheel recovers between balls;
 * {@link #getPauses()} counts how often the flywheel dipping stopped the feed, so the feed speed can be
 * turned down until it stays at 0.
 * <p>
 * Aim is handled more loosely once feeding has started (vision noise wiggles the targets), and a brief
 * loss of the tag (a dropped camera frame) is ridden through for {@link #GRACE_S}.
 */
public final class FeedGate {
    // Flywheel: always strict, never forgiven
    static final double RPS_TOL = 2.0;
    // Aim to start feeding
    static final double START_YAW_DEG = 3.0;
    static final double START_HOOD_DEG = 2.0;
    // Aim to keep feeding once started
    static final double KEEP_YAW_DEG = 6.0;
    static final double KEEP_HOOD_DEG = 3.0;
    // How long feeding continues through a lost tag or an aim wobble
    static final double GRACE_S = 0.25;

    private boolean feeding = false;
    private double lastGoodTime = Double.NEGATIVE_INFINITY;
    private int pauses = 0;

    /** Call when the shoot button is pressed, so each press has to be ready before feeding. */
    public void reset() {
        feeding = false;
        lastGoodTime = Double.NEGATIVE_INFINITY;
        pauses = 0;
    }

    /** How many times this trigger pull the flywheel dipped too far and stopped the feed. */
    public int getPauses() {
        return pauses;
    }

    public boolean update(double now, Shot shot, Rotation2d turretAngle, double flywheelRps, double hoodDeg) {
        if (shot != null && shot.reachable) {
            if (Math.abs(flywheelRps - shot.velocity_rPs) >= RPS_TOL) {
                // Hold the ball until the flywheel is back on speed. Aim is still fine, so keep the
                // feeding state: it resumes as soon as the flywheel recovers.
                if (feeding && now - lastGoodTime <= GRACE_S) pauses++;
                lastGoodTime = Double.NEGATIVE_INFINITY;
                return false;
            }
            double yawErr = Math.abs(turretAngle.minus(shot.yaw).getDegrees());
            double hoodErr = Math.abs(hoodDeg - shot.tilt.getDegrees());
            boolean aimed = feeding
                ? yawErr < KEEP_YAW_DEG && hoodErr < KEEP_HOOD_DEG
                : yawErr < START_YAW_DEG && hoodErr < START_HOOD_DEG;
            if (aimed) {
                feeding = true;
                lastGoodTime = now;
                return true;
            }
        }
        // Lost the tag or aim wobbled: keep going briefly, then stop and require full aim again
        if (now - lastGoodTime > GRACE_S) feeding = false;
        return feeding && now - lastGoodTime <= GRACE_S;
    }
}
