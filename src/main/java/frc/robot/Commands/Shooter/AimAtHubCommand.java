package frc.robot.Commands.Shooter;


// Import WPILib Libraries
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
// Import Actors, Utils & Constants
import frc.robot.Actors.Subsystems.Shooter.Shooter;
import frc.robot.Actors.Subsystems.Shooter.Turret;
import java.util.function.Supplier;
import frc.robot.Utils.ShotPredictor;
import frc.robot.Utils.ShotPredictor.Shot;
import frc.robot.Constants.ShooterConstants;

public class AimAtHubCommand extends Command {
    // Real Variables
    private final Shooter shooter;
    private final Supplier<Pose2d> robotPoseSupplier;
    private final Supplier<ChassisSpeeds> robotVelSupplier;

    /**
     * Creates and sets up the ShootCommand
     * 
     * @param shooter The subsystem to be controlled by the command ({@link Shooter})
     * @param turret The subsystem to be controlled by the command ({@link Turret})
     * @param robotPoseSupplier The pose supplier of the robot drivetrain to get its current position live
     * @param robotVelSupplier the vel supplier of the robot drivetrain to get its current vel live
     */
    public AimAtHubCommand(
        Shooter shooter,
        Supplier<Pose2d> robotPoseSupplier,
        Supplier<ChassisSpeeds> robotVelSupplier
    ) {
        // Assign the variables and add the subsystem as a requirement to the command
        this.robotPoseSupplier = robotPoseSupplier;
        this.robotVelSupplier = robotVelSupplier;
        this.shooter = shooter;
        addRequirements(shooter);
    }

    @Override
    public void initialize() {

    }

    @Override
    public void execute() {
        Shot shot = Robot.shot;
        if (shot == null || !shot.reachable) {
            shooter.setRPS(0);
            return;
        }
        shooter.setHoodAngle(shot.tilt.getDegrees());
        shooter.setRPS(shot.velocity_rPs);
    }

    @Override
    public void end(boolean interrupted) {
        this.shooter.setHoodAngle(0);
        this.shooter.setRPS(0);
    }

    @Override
    public boolean isFinished() {
        // Do not end the command
        return false;
    }
}