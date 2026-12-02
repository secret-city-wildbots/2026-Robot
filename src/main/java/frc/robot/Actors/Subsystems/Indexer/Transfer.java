package frc.robot.Actors.Subsystems.Indexer;

import edu.wpi.first.wpilibj.DigitalInput;
// Import WPILib Libraries
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// Import Actors, Utils & Constants
import frc.robot.Actors.Motor;
import frc.robot.Utils.MotorType;
import frc.robot.Utils.RotationDir;
import frc.robot.Constants.IndexerConstants;
import edu.wpi.first.wpilibj.Timer;

public class Transfer extends SubsystemBase {

    // Define variables
    public Motor motor; // Motor to control the transfer
    private boolean feeding = false; // Commanded to push balls into the shooter (used by the simulation)
    
    // Beam break + BPS tracking
    private DigitalInput bpsBeamBreak;
    private boolean lastBeamState;
    public static double bps;
    private int ballCount;
    
    // Measuring flag
    private boolean isMeasuring;

    // Timer for measurement window
    private Timer timer;

    /**
     * Transfer Constructor
     */
    public Transfer() {
        // Configure the transfer motor
        this.motor = new Motor(IndexerConstants.transferMotorID, MotorType.TFX, "rio");
        this.motor.motorConfig.direction = RotationDir.Clockwise;
        this.motor.motorConfig.dutyCycleClosedLoopRampPeriod = 0.3;
        this.motor.motorConfig.peakReverseDC = -0.3; //?
        this.motor.motorConfig.brake = false;
        this.motor.applyConfig();
        this.motor.slot0TFX.kV = 0.01;
        this.motor.pid(0.1, 0.0, 0.0); // Setup the transfer PID

        // Beam break setup
        this.bpsBeamBreak = new DigitalInput(IndexerConstants.bpsBeamBreakPort);
        this.lastBeamState = this.bpsBeamBreak.get();

        // BPS tracking
        Transfer.bps = 0.0;
        this.ballCount = 0;

        // Timer setup
        this.timer = new Timer();
        
        this.isMeasuring = false;
    }

    public double getTemp() {
        return this.motor.getTemp();
    }

    // Motor Controls

    /**
     * Sets indexer motor output (-1.0 to 1.0)
     * @param percent
     */
    public void set(double percent) {
        // Send the output to the motor
        feeding = percent > 0;
        motor.dc(percent);
    }

     /**
     * Set target RPS
     * @param rps
     */
    public void setRPS(double rps) {
        // Send the output to the motor
        feeding = rps > 0;
        motor.vel(rps);
    }

    /**
     * Stop motor
     */
    public void stop() {
        // Send the output to the motor
        feeding = false;
        motor.vel(0.0);
    }

    /** @return true if the transfer was last commanded to push balls into the shooter */
    public boolean isFeeding() {
        return feeding;
    }

    /**
     * Get current RPS from internal encoder
     */
    public double getRPS() {
        // Send the output to the motor
        return motor.vel();
    }

    /**
     * Start measuring a shooting cycle
     */
    public void startMeasuring() {
        isMeasuring = true;

        ballCount = 0;
        Transfer.bps = 0.0;

        timer.reset();
        timer.start();
    }

    /**
     * Stop measuring
     */
    public void stopMeasuring() {
        isMeasuring = false;

        timer.stop();
        timer.reset();

        ballCount = 0;
        Transfer.bps = 0.0;
    }

    @Override
    public void periodic() {
        boolean currentBeamState = this.bpsBeamBreak.get();

        if (isMeasuring) {

            // Detect ball passing (edge detection)
            if (lastBeamState && !currentBeamState) {
                ballCount++;
            }

            double time = timer.get();

            if (time > 0.0) {
                Transfer.bps = this.ballCount / time;
            } else {
                Transfer.bps = 0.0;
            }
        }

        lastBeamState = currentBeamState;
    }
}