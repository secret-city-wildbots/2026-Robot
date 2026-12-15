package frc.robot.Utils;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import frc.robot.Utils.SingleTagVision.AimPoint;
import org.junit.jupiter.api.Test;

class TagMemoryTest {
    @Test void nothingRememberedUntilATagIsSeen() {
        var memory = new TagMemory();
        assertTrue(memory.recall(new Pose2d()).isEmpty());
    }

    @Test void pointStaysPutOnTheFloorAsTheRobotDrivesAndTurns() {
        var memory = new TagMemory();
        // Seen 3 m straight ahead, 0.4 m left, 0.6 m up, from the odometry origin
        memory.remember(new AimPoint(new Translation3d(3, 0.4, 0.6), true), new Pose2d(), 10.0);

        // Robot drove 1 m forward: the point is now 2 m ahead
        var p = memory.recall(new Pose2d(1, 0, new Rotation2d())).orElseThrow();
        assertEquals(2.0, p.position().getX(), 1e-9);
        assertEquals(0.4, p.position().getY(), 1e-9);
        assertEquals(0.6, p.position().getZ(), 1e-9);
        assertTrue(p.useMeasuredHeight());

        // Robot turned 90 deg left in place: the point is now on its right
        p = memory.recall(new Pose2d(0, 0, Rotation2d.fromDegrees(90))).orElseThrow();
        assertEquals(0.4, p.position().getX(), 1e-9);
        assertEquals(-3.0, p.position().getY(), 1e-9);

        assertEquals(2.5, memory.ageSeconds(12.5), 1e-9);
    }

    @Test void zeroingTheHeadingDoesNotMoveTheRememberedPoint() {
        var memory = new TagMemory();
        var pose = new Pose2d(1, 2, Rotation2d.fromDegrees(37));
        memory.remember(new AimPoint(new Translation3d(3, 0.4, 0.6), true), pose, 0);
        // seedFieldCentric: same spot on the floor, heading now reads 0
        var zeroed = new Pose2d(1, 2, Rotation2d.kZero);
        memory.reanchor(pose, zeroed);
        var p = memory.recall(zeroed).orElseThrow();
        assertEquals(3.0, p.position().getX(), 1e-9);
        assertEquals(0.4, p.position().getY(), 1e-9);
        assertEquals(0.6, p.position().getZ(), 1e-9);
    }

    @Test void usesThePoseWhenTheFrameWasTakenNotNow() {
        var memory = new TagMemory();
        // Frame was captured when the robot was at (2, 1) facing 180 deg; the tag was 3 m ahead of it
        var atCapture = new Pose2d(2, 1, Rotation2d.fromDegrees(180));
        memory.remember(new AimPoint(new Translation3d(3, 0, 1), false), atCapture, 0);
        // Same pose now: same robot-relative point back
        var p = memory.recall(atCapture).orElseThrow();
        assertEquals(3.0, p.position().getX(), 1e-9);
        assertEquals(0.0, p.position().getY(), 1e-9);
        assertFalse(p.useMeasuredHeight());

        memory.forget();
        assertTrue(memory.recall(atCapture).isEmpty());
    }
}
