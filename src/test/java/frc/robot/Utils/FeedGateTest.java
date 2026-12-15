package frc.robot.Utils;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Rotation2d;
import frc.robot.Utils.ShotPredictor.Shot;
import org.junit.jupiter.api.Test;

class FeedGateTest {
    private static final Rotation2d ON = Rotation2d.fromDegrees(10);

    private static Shot shot() {
        var s = new Shot();
        s.yaw = Rotation2d.fromDegrees(10);
        s.velocity_rPs = 50;
        s.tilt = Rotation2d.fromDegrees(20);
        return s;
    }

    @Test void neverFeedsWhileTheFlywheelIsOffSpeedEvenMidStream() {
        var gate = new FeedGate();
        var s = shot();
        assertFalse(gate.update(0.00, s, ON, 44, 20)); // spinning up
        assertTrue(gate.update(0.02, s, ON, 49.5, 20)); // on speed
        // A ball pulls the flywheel 3 RPS down: hold the next ball, no grace
        assertFalse(gate.update(0.04, s, ON, 47, 20));
        assertFalse(gate.update(0.06, s, ON, 47.5, 20));
        assertEquals(1, gate.getPauses());
        // Back on speed: resumes straight away, aim still on the looser tolerance
        assertTrue(gate.update(0.08, s, Rotation2d.fromDegrees(14), 49, 21));
    }

    @Test void steadyStreamAtSpeedCountsNoPauses() {
        var gate = new FeedGate();
        var s = shot();
        for (int i = 0; i < 50; i++) {
            assertTrue(gate.update(i * 0.02, s, ON, 50 - (i % 3) * 0.5, 20));
        }
        assertEquals(0, gate.getPauses());
    }

    @Test void ridesThroughABriefTagDropoutButStopsOnALongOne() {
        var gate = new FeedGate();
        var s = shot();
        assertTrue(gate.update(0.00, s, ON, 50, 20));
        assertTrue(gate.update(0.10, null, ON, 50, 20));
        assertTrue(gate.update(0.24, null, ON, 50, 20));
        assertFalse(gate.update(0.30, null, ON, 50, 20));
        // Once stopped, the looser aim tolerance no longer applies
        assertFalse(gate.update(0.32, s, Rotation2d.fromDegrees(14), 50, 21));
    }

    @Test void unreachableShotNeverFeedsAndResetRequiresReadyAgain() {
        var gate = new FeedGate();
        var s = shot();
        s.reachable = false;
        assertFalse(gate.update(0.00, s, ON, 50, 20));

        var ok = shot();
        assertTrue(gate.update(1.00, ok, ON, 50, 20));
        gate.reset();
        assertFalse(gate.update(1.02, ok, Rotation2d.fromDegrees(14), 50, 21));
        assertEquals(0, gate.getPauses());
    }
}
