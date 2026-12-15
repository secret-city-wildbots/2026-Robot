package frc.robot.Commands.Indexer;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.Timer;
// Import WPILib Commands
import edu.wpi.first.wpilibj2.command.Command;

// Import Actors, Utils & Constants
import frc.robot.Actors.Subsystems.Indexer.Indexer;
import frc.robot.Actors.Subsystems.Indexer.Transfer;
import frc.robot.Constants.IndexerConstants;

public class SpinAndFeedCommand extends Command {

    // Initialize the subsystems
    private final Transfer transfer;
    private final Indexer indexer;

    // Initialize the speeds
    private final double transferRPS;
    private final double indexerRPS;

    private final Supplier<Boolean> isLocked;

    private Timer pulseTimer;
    private boolean pulse = true;
    private double pulseTime;

    /**
     * Creates and sets up the SpinFuelCommand
     * 
     * @param transfer The subsystem to be controlled by the command ({@link Transfer})
     * @param indexer The subsystem to be controlled by the command ({@link Indexer})
     * @param transferRPS The rps for the transfer
     * @param indexerRPS The rps for the indexer and roller bed
     * @param isLocked if its locked
     */
    public SpinAndFeedCommand(
        Transfer transfer,
        Indexer indexer,
        double transferRPS,
        double indexerRPS,
        Supplier<Boolean> isLocked,
        double pulseTime
        ) {
        // Set the subystems
        this.transfer = transfer;
        this.indexer = indexer;

        // Set the speeds
        this.transferRPS = transferRPS;
        this.indexerRPS = indexerRPS;
        this.isLocked = isLocked;
        this.pulseTimer = new Timer();
        this.pulseTime = pulseTime;

        // Add subsystem requirements
        addRequirements(transfer, indexer);
    }

    @Override
    public void initialize() {
        pulseTimer.reset();
        pulseTimer.start();
        // Start the transfer motor and reset the timer
    }

    @Override
    public void execute() {
        if (this.isLocked.get()) {
            transfer.setRPS(transferRPS);
            indexer.setRPS((pulse) ? indexerRPS:0.0, IndexerConstants.rollerRPS);
        } else {
            transfer.setRPS(0.0);
            indexer.setRPS(0.0, 0.0);
        }
        if (pulseTime > 0.0 && pulseTimer.get() > ((pulse) ? pulseTime:0.3)) {
            pulseTimer.reset();
            pulse = !pulse;
        }
    }

    @Override
    public void end(boolean interrupted) {
        // Turn off all motors
        transfer.setRPS(0.0);
        indexer.setRPS(0.0, 0.0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
    
}
