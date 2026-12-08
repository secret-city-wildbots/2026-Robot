package frc.robot.Utils;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.TurretConstants;
import org.junit.jupiter.api.Test;

class SingleTagOffsetTest {
    private static final long NOW = 1_000_000;
    private static final SingleTagVision.Camera CAMERA = new SingleTagVision.Camera(
        "front", new Translation3d(0.2, 0.3, 0.4), new Rotation3d());
    private static final Translation3d CENTER = new Translation3d(2.2, 0.3, 0.4);

    private static SingleTagVision.PrimaryPose pose(int id, long time, double pitch, double yaw, double roll) {
        return new SingleTagVision.PrimaryPose(id, time, time, new double[] {0, 0, 2, pitch, yaw, roll});
    }

    @Test void appliesRightAndUpFromThePrintedTagsPerspective() {
        var point = SingleTagVision.offsetPoint(CAMERA, CENTER, 7, NOW, NOW, pose(7, NOW, 0, 0, 0), 1, 1)
            .orElseThrow();
        assertEquals(2.2, point.getX(), 1e-9);
        assertEquals(-0.7, point.getY(), 1e-9);
        assertEquals(1.4, point.getZ(), 1e-9);
    }

    @Test void movingRightOnAnObliqueTagAlsoChangesDepth() {
        var point = SingleTagVision.offsetPoint(CAMERA, CENTER, 7, NOW, NOW, pose(7, NOW, 0, 30, 0), 1, 0)
            .orElseThrow();
        assertEquals(1.7, point.getX(), 1e-9);
        assertEquals(0.3 - Math.sqrt(3) / 2, point.getY(), 1e-9);
    }

    @Test void refusesMismatchedStaleAndInconsistentPoseData() {
        assertTrue(SingleTagVision.offsetPoint(CAMERA, CENTER, 7, NOW, NOW,
            pose(8, NOW, 0, 0, 0), 1, 0).isEmpty());
        assertTrue(SingleTagVision.offsetPoint(CAMERA, CENTER, 7, NOW, NOW,
            pose(7, NOW - 100_000, 0, 0, 0), 1, 0).isEmpty());
        assertTrue(SingleTagVision.offsetPoint(CAMERA, new Translation3d(3.2, 0.3, 0.4), 7, NOW, NOW,
            pose(7, NOW, 0, 0, 0), 1, 0).isEmpty());
    }

    @Test void higherPointAdjustsHoodAndFlywheelAgainstTheHubBaseline() {
        var tagXY = TurretConstants.turretPos.plus(new Translation2d(2, 0));
        var speeds = new ChassisSpeeds();
        var baseline = ShotPredictor.predictRelative(tagXY, speeds);
        var higher = ShotPredictor.predictRelative(new SingleTagVision.AimPoint(
            new Translation3d(tagXY.getX(), tagXY.getY(), 2.8288), true), speeds);
        assertNotNull(higher);
        assertEquals(baseline.yaw.getDegrees(), higher.yaw.getDegrees(), 1e-9);
        assertTrue(higher.tilt.getDegrees() < baseline.tilt.getDegrees());
        assertTrue(higher.velocity_rPs > baseline.velocity_rPs);
    }

    @Test void unshiftedPointPreservesExistingShotAndUnreachableHeightIsRejected() {
        var tagXY = TurretConstants.turretPos.plus(new Translation2d(2, 0));
        var speeds = new ChassisSpeeds();
        var baseline = ShotPredictor.predictRelative(tagXY, speeds);
        var point = new Translation3d(tagXY.getX(), tagXY.getY(), 20);
        var same = ShotPredictor.predictRelative(new SingleTagVision.AimPoint(point, false), speeds);
        assertEquals(baseline.tilt, same.tilt);
        assertEquals(baseline.velocity_rPs, same.velocity_rPs, 1e-9);
        assertNull(ShotPredictor.predictRelative(new SingleTagVision.AimPoint(point, true), speeds));
    }
}
