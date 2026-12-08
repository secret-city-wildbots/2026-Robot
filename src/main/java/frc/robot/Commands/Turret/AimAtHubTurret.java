package frc.robot.Commands.Turret;


// Import WPILib Libraries
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Robot;
// Import Actors, Utils & Constants
import frc.robot.Actors.Subsystems.Shooter.Shooter;
import frc.robot.Actors.Subsystems.Shooter.Turret;
import frc.robot.Utils.ShotPredictor.Shot;

public class AimAtHubTurret extends Command {
    // Real Variables
    private final Turret turret;

    /**
     * Creates and sets up the ShootCommand
     * 
     * @param shooter The subsystem to be controlled by the command ({@link Shooter})
     * @param turret The subsystem to be controlled by the command ({@link Turret})
     * @param robotPoseSupplier The pose supplier of the robot drivetrain to get its current position live
     * @param robotVelSupplier the vel supplier of the robot drivetrain to get its current vel live
     */
    public AimAtHubTurret(
        Turret turret
    ) {
        // Assign the variables and add the subsystem as a requirement to the command
        this.turret = turret;
        addRequirements(turret);
    }

    @Override
    public void initialize() {

    }

    @Override
    public void execute() {
        Shot shot = Robot.shot;
        if (shot != null) {
            turret.setTargetAngle(shot.yaw);
        }
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        // Do not end the command
        return false;
    }
}