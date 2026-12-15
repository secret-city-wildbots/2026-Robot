package frc.robot.Commands.Shooter;

import java.util.function.Supplier;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants.IndexerConstants;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Robot;
import frc.robot.Utils.FeedGate;
import frc.robot.Actors.Subsystems.CommandSwerveDrivetrain;
import frc.robot.Actors.Subsystems.Shooter.Shooter;
import frc.robot.Actors.Subsystems.Shooter.Turret;
import frc.robot.Actors.Subsystems.Indexer.Indexer;
import frc.robot.Actors.Subsystems.Indexer.Transfer;
import frc.robot.Commands.Indexer.ClearTransferCommand;
import frc.robot.Commands.Indexer.SpinAndFeedCommand;

public class AimAndShootCommand extends ParallelCommandGroup {
    // Steady feeding in single-tag mode instead of stop/start on every ball
    private final FeedGate feedGate = new FeedGate();
    // Fraction of full indexer/transfer speed in single-tag mode. Turn it down until Feed Pauses stays 0
    // while shooting: then the flywheel recovers between balls and every ball leaves at full speed.
    private static final String FEED_SPEED_KEY = "Single Tag/Feed Speed (0-1)";
    private static final String FEED_PAUSES_KEY = "Single Tag/Feed Pauses";
    private static final double DEFAULT_FEED_SPEED = 0.6;
    static {
        SmartDashboard.setDefaultNumber(FEED_SPEED_KEY, DEFAULT_FEED_SPEED);
    }

    public AimAndShootCommand(
        Supplier<Pose2d> robotPoseSupplier,
        Supplier<ChassisSpeeds> robotVelSupplier,Indexer indexer, Transfer transfer, Shooter shooter, Turret turret) {
        addCommands(
            new AimAtHubCommand(shooter, robotPoseSupplier, robotVelSupplier),
            
            // new SequentialCommandGroup(
            //     new ParallelRaceGroup( //?                                   // Should not be need as we are letting it clear out rest of balls
            //         new ClearTransferCommand(transfer, indexer),
            //         new WaitCommand(0.6)
            // ),

            new WaitCommand(0.1).andThen(Commands.runOnce(feedGate::reset), new SpinAndFeedCommand(transfer, indexer, IndexerConstants.transferRPS, IndexerConstants.indexerRPS, () -> {
                if (!Robot.SINGLE_TAG_MODE) return turret.isLocked();
                boolean feed = feedGate.update(Timer.getFPGATimestamp(), Robot.shot,
                    turret.getTurretAngle(), shooter.getRPS(), shooter.getPos());
                SmartDashboard.putNumber(FEED_PAUSES_KEY, feedGate.getPauses());
                return feed;
            }, () -> Robot.SINGLE_TAG_MODE ? SmartDashboard.getNumber(FEED_SPEED_KEY, DEFAULT_FEED_SPEED) : 1.0))
        );
        addRequirements(shooter, transfer, indexer);
    }
}
