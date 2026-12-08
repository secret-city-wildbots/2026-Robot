package frc.robot.Utils;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import org.junit.jupiter.api.Test;

class SingleTagVisionTest {
    private static final long NOW = 1_000_000;
    private static final SingleTagVision.Camera FRONT = new SingleTagVision.Camera(
        "front", new Translation3d(), new Rotation3d());
    private static final SingleTagVision.Camera LEFT = new SingleTagVision.Camera(
        "left", new Translation3d(0, 0.3, 0.5), new Rotation3d(0, 0, Math.PI / 2));

    private static SingleTagVision.Frame frame(SingleTagVision.Camera camera, long time, double... data) {
        return new SingleTagVision.Frame(camera, time, data);
    }

    @Test void choosesNearestMatchingIdAcrossCameras() {
        var target = SingleTagVision.nearest(1, NOW,
            frame(FRONT, NOW, 2, 0, 0, 1, 1, 1, 0, 1, 0, 0, 1, 4, 4, 0),
            frame(LEFT, NOW, 1, 0, 0, 1, 2, 2.3, 0)).orElseThrow();
        assertEquals(0, target.getX(), 1e-9);
        assertEquals(2.3, target.getY(), 1e-9);
        assertEquals(0.5, target.getZ(), 1e-9);
    }

    @Test void autoModeChoosesNearestRegardlessOfIdOrCamera() {
        var target = SingleTagVision.nearest(-1, NOW,
            frame(FRONT, NOW, 1, 0, 0, 1, 4, 4, 0, 0, 0, 0, 1, 3, 3, 0),
            frame(LEFT, NOW, 7, 0, 0, 1, 2, 2.3, 0),
            frame(FRONT, NOW - 500_000, 3, 0, 0, 1, 1, 1, 0)).orElseThrow();
        assertEquals(0, target.getX(), 1e-9);
        assertEquals(2.3, target.getY(), 1e-9);
    }

    @Test void rejectsStaleInvalidAndWrongIdFrames() {
        assertTrue(SingleTagVision.nearest(1, NOW,
            frame(FRONT, NOW - 500_000, 1, 0, 0, 1, 1, 1, 0),
            frame(FRONT, NOW, 2, 0, 0, 1, 1, 1, 0),
            frame(FRONT, NOW, 1, 0, 0, 1, 0, 0, 0),
            frame(FRONT, NOW, 1, 0)).isEmpty());
    }

    @Test void rawAnglesAreRightPositiveAndPitchUsesCameraMount() {
        var pitched = new SingleTagVision.Camera("pitched", new Translation3d(),
            new Rotation3d(0, -Math.toRadians(20), 0));
        var target = SingleTagVision.nearest(0, NOW,
            frame(pitched, NOW, 0, 10, 0, 1, 3, 3, 0)).orElseThrow();
        assertTrue(target.getY() < 0);
        assertTrue(target.getZ() > 0);
        assertEquals(3, target.getNorm(), 1e-9);
    }
}
