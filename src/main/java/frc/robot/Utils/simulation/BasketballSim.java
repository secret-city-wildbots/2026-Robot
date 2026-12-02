package frc.robot.Utils.simulation;

import static edu.wpi.first.units.Units.Meters;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.Locale;

import org.ironmaple.simulation.IntakeSimulation;
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.AbstractDriveTrainSimulation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.BooleanEntry;
import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;

import frc.robot.Robot;
import frc.robot.Utils.simulation.BallFlightSim.ShotResult;
import frc.robot.Utils.simulation.BallFlightSim.ShotSettings;

import frc.robot.Actors.Subsystems.CommandSwerveDrivetrain;
import frc.robot.Actors.Subsystems.Indexer.Transfer;
import frc.robot.Actors.Subsystems.Intake.Intake;
import frc.robot.Actors.Subsystems.Intake.IntakeExtension;
import frc.robot.Actors.Subsystems.Shooter.Shooter;
import frc.robot.Actors.Subsystems.Shooter.Turret;
import frc.robot.Constants.ShooterConstants;
import frc.robot.Constants.TurretConstants;

/**
 * Simulates the robot's Fuel handling on the basketball court: picking Fuel up with the front intake
 * and shooting it out of the turret with whatever the shooter, hood and turret were commanded to do.
 * <p>
 * Publishes everything under NetworkTables "Basketball/" for AdvantageScope.
 */
public class BasketballSim {
    private static final int HOPPER_CAPACITY = 50;
    private static final int PRELOADED_FUEL = 8;
    /** Intake only grabs Fuel when the arm is extended past this */
    private static final double INTAKE_DEPLOYED_DEGREES = 60.0;

    private final BasketballArena arena;
    private final AbstractDriveTrainSimulation driveSim;
    private final IntakeSimulation intakeSim;
    private final Intake intake;
    private final IntakeExtension intakeExtension;
    private final Transfer transfer;
    private final Shooter shooter;
    private final Turret turret;

    private double lastShotTime = 0.0;

    private final NetworkTable table = NetworkTableInstance.getDefault().getTable("Basketball");
    private final StructArrayPublisher<Pose3d> fuelPub = table.getStructArrayTopic("Fuel", Pose3d.struct).publish();
    private final IntegerPublisher heldPub = table.getIntegerTopic("HeldFuel").publish();
    private final IntegerPublisher shotsPub = table.getIntegerTopic("Shots").publish();
    private final IntegerPublisher blueMakesPub = table.getIntegerTopic("Makes/BlueHoop").publish();
    private final IntegerPublisher redMakesPub = table.getIntegerTopic("Makes/RedHoop").publish();
    private final IntegerPublisher missesPub = table.getIntegerTopic("Misses").publish();
    private final DoublePublisher lastRpsPub = table.getDoubleTopic("LastShot/FlywheelRPS").publish();
    private final DoublePublisher lastHoodPub = table.getDoubleTopic("LastShot/HoodDegrees").publish();
    private final DoublePublisher lastTurretPub = table.getDoubleTopic("LastShot/TurretDegrees").publish();
    private final DoublePublisher lastSpeedPub = table.getDoubleTopic("LastShot/ExitSpeed_mps").publish();
    private final DoublePublisher lastDistPub = table.getDoubleTopic("LastShot/Distance_m").publish();
    private final StringPublisher lastResultPub = table.getStringTopic("ShotLog/LastResult").publish();

    /*
     * Knobs for how the simulated shooter turns setpoints into a ball in the air, under "Tuning/Sim/"
     * (edit live in AdvantageScope with Tuning Mode on). Calibrate them against a few real shots.
     */
    private final NetworkTable simTuning = NetworkTableInstance.getDefault().getTable("Tuning").getSubTable("Sim");
    /** Ball exit speed / flywheel surface speed. 0.40 is what made the old FRC hub tables hit the hub. */
    private final DoubleEntry exitSpeedRatio = simTuning.getDoubleTopic("ExitSpeedRatio").getEntry(0.40);
    /** Height of the ball above the floor as it leaves the shooter, meters (a guess, measure the real robot) */
    private final DoubleEntry shooterHeight = simTuning.getDoubleTopic("ShooterHeight_m").getEntry(0.5);
    private final DoubleEntry shotsPerSecond = simTuning.getDoubleTopic("ShotsPerSecond").getEntry(5.0);
    /** Set true to fill the hopper; it flips itself back to false */
    private final BooleanEntry refillHopper = simTuning.getBooleanTopic("RefillHopper").getEntry(false);

    /* Every finished shot is appended here, ready to fit equations from (in the project folder when simulating) */
    private final File shotLogFile = new File(Filesystem.getOperatingDirectory(), "basketball-shots.csv");

    public BasketballSim(
        CommandSwerveDrivetrain drivetrain,
        Intake intake,
        IntakeExtension intakeExtension,
        Transfer transfer,
        Shooter shooter,
        Turret turret
    ) {
        this.arena = (BasketballArena) SimulatedArena.getInstance();
        this.driveSim = drivetrain.getDriveSimulation();
        this.intake = intake;
        this.intakeExtension = intakeExtension;
        this.transfer = transfer;
        this.shooter = shooter;
        this.turret = turret;

        this.intakeSim = IntakeSimulation.OverTheBumperIntake(
            "Fuel", driveSim, Meters.of(0.6), Meters.of(0.25), IntakeSimulation.IntakeSide.FRONT, HOPPER_CAPACITY);
        this.intakeSim.setGamePiecesCount(PRELOADED_FUEL);

        exitSpeedRatio.setDefault(0.40);
        shooterHeight.setDefault(0.5);
        shotsPerSecond.setDefault(5.0);
        refillHopper.setDefault(false);
    }

    /** Call from Robot.simulationPeriodic() */
    public void periodic() {
        // The physics thread steps the arena every 2 ms; hold its lock so we never change it mid-step
        synchronized (arena) {
            if (intake.isRunning() && intakeExtension.getPos() >= INTAKE_DEPLOYED_DEGREES) {
                intakeSim.startIntake();
            } else {
                intakeSim.stopIntake();
            }

            if (refillHopper.get()) {
                intakeSim.setGamePiecesCount(HOPPER_CAPACITY);
                refillHopper.set(false);
            }

            double now = Timer.getFPGATimestamp();
            boolean firing = transfer.isFeeding() && shooter.getTargetRPS() > 1.0;
            double shotPeriod = 1.0 / Math.max(shotsPerSecond.get(), 0.1);
            if (firing && now - lastShotTime >= shotPeriod && intakeSim.obtainGamePieceFromIntake()) {
                lastShotTime = now;
                shoot();
            }

            for (ShotResult r = arena.ballFlight.pollResult(); r != null; r = arena.ballFlight.pollResult()) {
                logShot(r);
            }

            fuelPub.set(arena.getFuelPoses());
            heldPub.set(intakeSim.getGamePiecesAmount());
            shotsPub.set(arena.ballFlight.getShots());
            blueMakesPub.set(arena.ballFlight.getBlueMakes());
            redMakesPub.set(arena.ballFlight.getRedMakes());
            missesPub.set(arena.ballFlight.getMisses());
        }
    }

    private void shoot() {
        Pose2d robotPose = driveSim.getSimulatedDriveTrainPose();
        ChassisSpeeds robotVel = driveSim.getDriveTrainSimulatedChassisSpeedsFieldRelative();

        // The turret sits off-center, so it also picks up speed from the robot spinning
        Translation2d turretOffset = TurretConstants.turretPos.rotateBy(robotPose.getRotation());
        Translation2d turretPos = robotPose.getTranslation().plus(turretOffset);
        double spinVx = -robotVel.omegaRadiansPerSecond * turretOffset.getY();
        double spinVy = robotVel.omegaRadiansPerSecond * turretOffset.getX();

        // Hood angle is measured from vertical (ShotPredictor.getTilt returns 90 - elevation)
        double rps = shooter.getTargetRPS();
        double hoodDegrees = shooter.getTargetHoodAngle();
        double turretDegrees = turret.getTurretDegrees();
        double elevation = Math.toRadians(90.0 - hoodDegrees);
        double azimuth = robotPose.getRotation().getRadians() + Math.toRadians(turretDegrees);
        double exitSpeed = rps * 2.0 * Math.PI * ShooterConstants.wheelRadius_m * exitSpeedRatio.get();
        double horizontal = exitSpeed * Math.cos(elevation);

        // Log the distance ShotPredictor evaluated its equations at, so the CSV lines up with them
        double distance = (Robot.shot != null) ? Robot.shot.distance_m : Double.NaN;

        arena.ballFlight.launch(
            new Translation3d(turretPos.getX(), turretPos.getY(), shooterHeight.get()),
            new Translation3d(
                horizontal * Math.cos(azimuth) + robotVel.vxMetersPerSecond + spinVx,
                horizontal * Math.sin(azimuth) + robotVel.vyMetersPerSecond + spinVy,
                exitSpeed * Math.sin(elevation)),
            new ShotSettings(distance, rps, hoodDegrees));

        lastRpsPub.set(rps);
        lastHoodPub.set(hoodDegrees);
        lastTurretPub.set(turretDegrees);
        lastSpeedPub.set(exitSpeed);
        lastDistPub.set(distance);
    }

    private void logShot(ShotResult r) {
        String summary = String.format("%s  d=%.2f m  rps=%.1f  hood=%.1f deg  peak=%.2f m%s%s",
            r.result(), r.settings().distance_m(), r.settings().rps(), r.settings().hoodDegrees(), r.peakHeight_m(),
            r.hitBackboard() ? "  board" : "", r.hitRim() ? "  rim" : "");
        lastResultPub.set(summary);

        boolean newFile = !shotLogFile.exists();
        try (PrintWriter out = new PrintWriter(new FileWriter(shotLogFile, true))) {
            if (newFile) {
                out.println("time_s,distance_m,rps,hood_deg,exit_ratio,shooter_height_m,result,hit_backboard,hit_rim,peak_height_m,time_to_hoop_s");
            }
            out.printf(Locale.US, "%.2f,%.3f,%.2f,%.2f,%.3f,%.3f,%s,%b,%b,%.3f,%.3f%n",
                Timer.getFPGATimestamp(), r.settings().distance_m(), r.settings().rps(), r.settings().hoodDegrees(),
                exitSpeedRatio.get(), shooterHeight.get(), r.result(), r.hitBackboard(), r.hitRim(),
                r.peakHeight_m(), r.timeToHoop_s());
        } catch (IOException e) {
            DriverStation.reportWarning("Couldn't write " + shotLogFile + ": " + e.getMessage(), false);
        }
    }
}
