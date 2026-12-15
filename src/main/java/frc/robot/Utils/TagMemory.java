package frc.robot.Utils;

import java.util.Optional;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Utils.SingleTagVision.AimPoint;

/**
 * Remembers the last aim point (tag + offsets) so the robot can keep shooting there after every camera
 * loses the tag.
 * <p>
 * The point is stored pinned to the floor using the drivetrain's odometry (wheels + gyro), not a field
 * pose from vision. Only how far the robot has moved since it last saw the tag matters, so odometry
 * error doesn't build up from the start of the match, only over the time since the tag was lost.
 */
public final class TagMemory {
    private Translation3d odomPoint; // aim point in the odometry frame
    private boolean useMeasuredHeight;
    private double seenAt = Double.NaN;

    /**
     * @param robotRelative the aim point the cameras just produced, relative to the robot
     * @param poseAtCapture the odometry pose when that camera frame was taken
     * @param now current time in seconds
     */
    public void remember(AimPoint robotRelative, Pose2d poseAtCapture, double now) {
        odomPoint = toOdometry(poseAtCapture, robotRelative.position());
        useMeasuredHeight = robotRelative.useMeasuredHeight();
        seenAt = now;
    }

    /** The remembered aim point relative to where the robot is now, or empty if nothing is remembered. */
    public Optional<AimPoint> recall(Pose2d poseNow) {
        if (odomPoint == null) return Optional.empty();
        return Optional.of(new AimPoint(toRobot(poseNow, odomPoint), useMeasuredHeight));
    }

    public double ageSeconds(double now) {
        return now - seenAt;
    }

    /**
     * Call when the odometry pose is reset (e.g. seedFieldCentric) so the remembered point stays at the
     * same spot on the floor. {@code before} and {@code after} are the same physical robot position,
     * written in the old and new odometry frames.
     */
    public void reanchor(Pose2d before, Pose2d after) {
        if (odomPoint == null) return;
        odomPoint = toOdometry(after, toRobot(before, odomPoint));
    }

    public void forget() {
        odomPoint = null;
        seenAt = Double.NaN;
    }

    static Translation3d toOdometry(Pose2d pose, Translation3d robotRelative) {
        Translation2d xy = robotRelative.toTranslation2d().rotateBy(pose.getRotation()).plus(pose.getTranslation());
        return new Translation3d(xy.getX(), xy.getY(), robotRelative.getZ());
    }

    static Translation3d toRobot(Pose2d pose, Translation3d odometryPoint) {
        Translation2d xy = odometryPoint.toTranslation2d().minus(pose.getTranslation())
            .rotateBy(pose.getRotation().unaryMinus());
        return new Translation3d(xy.getX(), xy.getY(), odometryPoint.getZ());
    }
}
