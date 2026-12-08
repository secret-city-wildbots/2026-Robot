package frc.robot.Utils;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableInstance;
import frc.robot.Constants.TurretConstants;
import org.junit.jupiter.api.Test;

class SingleTagShotTest {
    private static ShotPredictor.Shot atDistance(double meters) {
        return ShotPredictor.predictRelative(TurretConstants.turretPos.plus(new Translation2d(meters, 0)),
            new ChassisSpeeds());
    }

    @Test void closeTagUsesWvroxHubSetpointsNotBasketballSetpoints() {
        var shot = atDistance(1.2);
        assertNotNull(shot);
        assertEquals(48.693711, shot.velocity_rPs, 0.001);
        assertEquals(15.327887, shot.tilt.getDegrees(), 0.001);
        assertEquals(0, shot.yaw.getDegrees(), 0.001);
    }

    @Test void basketballFlywheelOverrideDoesNotAffectTagShot() {
        var entry = NetworkTableInstance.getDefault().getTable("Tuning").getEntry("FlywheelRPS");
        double previous = entry.getDouble(0);
        try {
            entry.setDouble(90);
            assertEquals(48.693711, atDistance(1.2).velocity_rPs, 0.001);
        } finally {
            entry.setDouble(previous);
        }
    }

    @Test void rejectsShotsOutsideConservativeHubDistanceWindow() {
        assertNull(atDistance(0.8));
        assertNotNull(atDistance(5.14));
        assertNull(atDistance(6));
    }
}
