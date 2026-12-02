package frc.robot.Actors.Subsystems.Shooter;

// Import WPILib Libraries
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// Import Phoneix6 Libraries
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

import frc.robot.Robot;
// Import Actors, Utils & Constants
import frc.robot.Actors.Motor;
//import frc.robot.Utils.HubShooterTrajectoryCalc;
import frc.robot.Utils.MotorType;
import frc.robot.Utils.RotationDir;
import frc.robot.Constants.ShooterConstants;

public class Shooter extends SubsystemBase {
    
    // initiate motors
    public Motor leadMotor;   // Motor to control the shooter (all commands come to this motor)
    public Motor followMotor; // Motor to control the shooter (this motor will just copy the lead motor)
    private Motor hoodMotor;        // Motor to control the hood of the shooter (angle the ball exits)

    // Last commanded setpoints (the simulation shoots with these, there is no motor physics in sim)
    private double targetRPS = 0.0;
    private double targetHoodDegrees = ShooterConstants.minDegree;


    public Shooter() {
        // Initialize the motors
        this.leadMotor = new Motor(ShooterConstants.leadMotorID, MotorType.TFX, "rio", true);
        this.followMotor = new Motor(ShooterConstants.followMotorID, MotorType.TFX, "rio", true);
        this.hoodMotor = new Motor(ShooterConstants.hoodMotorID, MotorType.TFX);

        // Configure the lead motor
        this.leadMotor.motorConfig.direction = RotationDir.CounterClockwise;
        this.leadMotor.motorConfig.peakReverseDC = -1.0;
        this.leadMotor.motorConfig.brake = false;
        this.leadMotor.applyConfig();
        this.leadMotor.slot0TFX.kV = 0.011;
        this.leadMotor.pid(0.05, 0.0, 0.0); // Setup the Shooter PID
        /*this.leadMotor.slot0TFX.kV = 0.0;
        this.leadMotor.pid(0.0, 0.0, 0.0); // Setup the Shooter PID*/

        this.leadMotor.motorTFX.getVelocity().setUpdateFrequency(1000.0);
        //this.leadMotor.motorTFX.getClosedLoopOutput().setUpdateFrequency(100.0);

        // Set the followMotor to follow the lead motor and make it opposed
        this.followMotor.motorTFX.setControl(new Follower(ShooterConstants.leadMotorID, MotorAlignmentValue.Opposed));
    
        this.hoodMotor.motorTFX.setPosition(0.02604);        // 5 degrees
        this.hoodMotor.motorConfig.direction = RotationDir.Clockwise;
        this.hoodMotor.applyConfig();
        this.hoodMotor.slot0TFX.kG = 0.025;
        this.hoodMotor.slot0TFX.GravityType = GravityTypeValue.Elevator_Static;
        this.hoodMotor.pid(0.35, 0.0, 0.012);
    }

    public void setBrake(boolean brake) {
        this.hoodMotor.motorConfig.brake = brake;
        this.hoodMotor.applyConfig();
    }

    /**
     * Set target RPS for the shooter
     * 
     * @param rps
     */
    public void setRPS(double rps) {
        // Send the output to the motor
        //if (Robot.shooterEnabled) {
            targetRPS = rps;
            leadMotor.vel(rps);
        //}
    }

    /**
     * Stop shooter motor - sets the target RPS for the shooter to 0.0
     */
    public void stop() {
        // Send the output to the motor
        targetRPS = 0.0;
        leadMotor.vel(0.0);
    }

    /**
     * Get current RPS from internal encoder (in simulation, the flywheel is always at its target)
     *
     * @return double (rps of the motors)
     */
    public double getRPS() {
        return RobotBase.isSimulation() ? targetRPS : leadMotor.vel();
    }

    /** @return the last commanded flywheel RPS */
    public double getTargetRPS() {
        return targetRPS;
    }

    /** @return the last commanded hood angle in degrees */
    public double getTargetHoodAngle() {
        return targetHoodDegrees;
    }

    public double getLeadTemp() {
        return this.leadMotor.getTemp();
    }
    public double getFollowTemp() {
        return this.followMotor.getTemp();
    }
    public double getHoodTemp() {
        return this.hoodMotor.getTemp();
    }

    public double getPos() {
        return RobotBase.isSimulation() ? targetHoodDegrees : motorRotationsToDegrees(hoodMotor.pos());
    }

    /**
     * Sets the hood angle target in degrees
     * 
     * @param degrees
     */
    public void setHoodAngle(double degrees) {
        degrees = MathUtil.clamp(degrees, ShooterConstants.minDegree, ShooterConstants.maxDegree);
        targetHoodDegrees = degrees;
        double motorRotations = degreesToMotorRotations(degrees);
        hoodMotor.pos(motorRotations);
    }

    /**
     * degreesToMotorRotations is a private function to calculate what the degrees translates to for motor rotations for the motor
     * 
     * @param degrees
     */
    private double degreesToMotorRotations(double degrees) {
        return (degrees - ShooterConstants.minDegree) * ShooterConstants.hoodGearRatio / 360.0;
    }

    /**
     * degreesToMotorRotations is a private function to calculate what the degrees translates to for motor rotations for the motor
     * 
     * @param degrees
     */
    private double motorRotationsToDegrees(double motorRotations) {
        return motorRotations * 360.0 / ShooterConstants.hoodGearRatio + ShooterConstants.minDegree;
    }

    @Override
    public void periodic() {
        /*if (!Robot.shooterEnabled && RobotState.isEnabled()) {
            this.setRPS(0.0);
        }*/
        //System.out.println("H: "+motorRotationsToDegrees(this.hoodMotor.pos()));
    }
}