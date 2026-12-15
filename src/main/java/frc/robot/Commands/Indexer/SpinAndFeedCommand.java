package frc.robot.Commands.Indexer;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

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
    private final DoubleSupplier speedScale; // 1.0 = full feed speed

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
        Supplier<Boolean> isLocked
        ) {
        this(transfer, indexer, transferRPS, indexerRPS, isLocked, () -> 1.0);
    }

    /** Same, with the feed speed scaled by speedScale (0-1), read every loop. */
    public SpinAndFeedCommand(
        Transfer transfer,
        Indexer indexer,
        double transferRPS,
        double indexerRPS,
        Supplier<Boolean> isLocked,
        DoubleSupplier speedScale
        ) {
        // Set the subystems
        this.transfer = transfer;
        this.indexer = indexer;

        // Set the speeds
        this.transferRPS = transferRPS;
        this.indexerRPS = indexerRPS;
        this.isLocked = isLocked;
        this.speedScale = speedScale;

        // Add subsystem requirements
        addRequirements(transfer, indexer);
    }

    @Override
    public void initialize() {
        // Start the transfer motor and reset the timer
    }

    @Override
    public void execute() {
        if (this.isLocked.get()) {
            double s = speedScale.getAsDouble();
            if (!Double.isFinite(s)) s = 1.0;
            s = Math.max(0.1, Math.min(1.0, s));
            transfer.setRPS(transferRPS * s);
            indexer.setRPS(indexerRPS * s, IndexerConstants.rollerRPS * s);
        } else {
            transfer.setRPS(0.0);
            indexer.setRPS(0.0, 0.0);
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
