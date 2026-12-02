package frc.robot.Utils;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.BasketballConstants;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.TurretConstants;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public class ShotPredictor {

    /*
     * Live flywheel tuning (motor 46 + its follower 47) under NetworkTables "Tuning/", editable in AdvantageScope
     * with Tuning Mode on. FlywheelRPS above 0 replaces getVelocity(); set it back to 0 to use the equation.
     * The hood always uses getTilt() and the turret still auto-aims.
     */
    private static final NetworkTable tuningTable = NetworkTableInstance.getDefault().getTable("Tuning");
    private static final DoubleEntry tuningFlywheelRPS = tuningTable.getDoubleTopic("FlywheelRPS").getEntry(0.0);
    // Read-only outputs, to see where you are and what the shooter is being told
    private static final DoublePublisher distancePub = tuningTable.getDoubleTopic("Distance_m").publish();
    private static final DoublePublisher equationRPSPub = tuningTable.getDoubleTopic("EquationRPS").publish();
    private static final DoublePublisher commandedRPSPub = tuningTable.getDoubleTopic("CommandedFlywheelRPS").publish();
    private static final DoublePublisher hoodPub = tuningTable.getDoubleTopic("HoodDegrees").publish();
    static {
        tuningFlywheelRPS.setDefault(0.0);
    }

    /**
     * Output of ShotPredictor: contains desired angle, velocity and speed.
     */
    public static class Shot {

        public Rotation2d yaw;
        public Rotation2d tilt;
        public double velocity_rPs;
        public double airtime_s;
        public double distance_m; // distance the equations were evaluated at
        public Translation2d robotPos;
        public Rotation2d robotRot;
        public ChassisSpeeds robotVel;
    }

    /**
     * Predict a shot given
     *
     * @param robotPoseSupplier The pose of the robot (continuous supplier)
     * @param robotVelSupplier The velocity of the robot (continuous
     * supplier)(robot relative)
     */
    public static Shot predict(Supplier<Pose2d> robotPoseSupplier,
            Supplier<ChassisSpeeds> robotVelSupplier) {

        // Alliance is empty until the DS/FMS sets it (always at sim startup), so default to Blue
        boolean isBlue = DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Blue;

        // Basketball: always aim at the center of our backboard, it gives the best chance of a make
        Translation2d targetPos = (isBlue ? BasketballConstants.blueBackboard : BasketballConstants.redBackboard).toTranslation2d();

        Shot shot = new Shot();

        Pose2d robotPose = robotPoseSupplier.get();
        Translation2d robotPos = robotPose.getTranslation();
        Rotation2d robotRot = robotPose.getRotation(); //?
        ChassisSpeeds robotVel = robotVelSupplier.get();

        boolean lobbing = false;

        Translation2d turretPos = robotPos.plus(TurretConstants.turretPos.rotateBy(robotRot));

        double distance = targetPos.getDistance(turretPos);
        // System.out.println(distance); // now published as Tuning/Distance_m
        double airtime = getAirtime(distance);

        shot.airtime_s = airtime;

        // predict robot future pos during flight (accounts for movement, allowing empirical calculations where there would otherwise be too many variables)
        Translation2d futureRobotPos = robotPos.plus(
                new Translation2d(robotVel.vxMetersPerSecond, robotVel.vyMetersPerSecond).times(airtime));
        Rotation2d futureRobotRot = robotRot.plus(
                new Rotation2d(robotVel.omegaRadiansPerSecond).times(0.0));//airtime));
        Translation2d futureTurretPos = futureRobotPos.plus(TurretConstants.turretPos.rotateBy(futureRobotRot));

        // yaw calculation
        Translation2d delta = targetPos.minus(futureTurretPos);
        Rotation2d fieldAngleToTarget = delta.getAngle();
        shot.yaw = fieldAngleToTarget.minus(futureRobotRot);

        // horizontal distance (adjusted by airtime)
        double futureDist = delta.getNorm();

        shot.velocity_rPs = ((lobbing) ? 0.8:1.0)*getVelocity(futureDist);
        shot.tilt = (lobbing) ? new Rotation2d(45.0/180*Math.PI):getTilt(futureDist);
        shot.distance_m = futureDist;

        distancePub.set(futureDist);
        equationRPSPub.set(shot.velocity_rPs);
        if (tuningFlywheelRPS.get() > 0.0) {
            shot.velocity_rPs = tuningFlywheelRPS.get();
        }
        commandedRPSPub.set(shot.velocity_rPs);
        hoodPub.set(shot.tilt.getDegrees());

        return shot;
    }

    /**
     * Flywheel RPS (motor 46, follower 47) for a shot at the backboard center, tuned in the basketball sim.
     * Fit from about 1-9 m; it flattens out and drops past ~14 m, so don't trust it beyond the tuned range.
     */
    public static double getVelocity(double dist) {
        return -0.0256711 * Math.pow(dist, 3) + 0.585679 * Math.pow(dist, 2) - 0.837666 * dist + 66.40306;
        // FRC hub version: return Math.pow(Math.E,0.422*(dist+1.911)) + 44.47;
    }

    /**
     * Hood angle (degrees from vertical) for a shot at the backboard center.
     * <p>
     * Fit to the most forgiving hood angle at each distance: hood x flywheel RPS was swept through the basketball
     * sim's ball physics (backboard, rim, net) from 1.5-9 m, straight on and 25/45 deg off to the side, and this
     * follows the angle with the widest range of RPS that still goes in, using no more than 90 RPS.
     * Assumes the sim's 0.40 exit speed ratio and 0.5 m shooter height; refit if those change a lot.
     */
    public static Rotation2d getTilt(double dist) {
        double hoodDegrees = 0.6932 + 14.3999 * Math.log(Math.max(dist, 0.5));
        return Rotation2d.fromDegrees(MathUtil.clamp(hoodDegrees, ShooterConstants.minDegree, ShooterConstants.maxDegree));
        // FRC hub version: return new Rotation2d((90-Math.min(Math.pow(0.475086, dist-4.67884)+63+(-1.37205*dist), 75))/180*Math.PI);
    }

    public static double getAirtime(double dist) {
        return 0.1*dist + 0.73;
        //return 0.0;//HubShooterTrajectoryCalc.lookupCache(dist).airtime_s;
        //return TurretConstants.turretBaseAirtime_s
        //        + TurretConstants.turretDistAirtime_sPm * dist;
    }
}