// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    // Operator Controller Port IDs
    public static final int DriverControllerPort = 0;
    public static final int ManipulatorControllerPort = 1;
  }

  public static class RobotConstants {
    // Robot loop time
    public static final int loopTime_ms = 20;
    public static final int motorCurLim = 17;
    public static final int motorImpCurLim = 35;
    public static final int driveCurLim = 30;
  }

  public static class VisionConstants {
    // Limelight Names
    public static final String[] limelightNames = {"limelight-front", "limelight-back", "limelight-left", "limelight-right"};
  }

  public static class IntakeConstants {
    // Intake motor CANBus IDs
    public static final int intakeMotorID = 40;
    public static final int extensionMotorID = 41;

    // Gear Ratios
    public static final double extensionGearRatio = 81.0;

    // Intake Ranges
    public static final double minDegree = 25.0;
    public static final double jostleDegree = 60;
    public static final double maxDegree = 118;
    public static final int intake_rps = 80;
  }

  public static class IndexerConstants {
    // CANBus IDs
    public static final int spinMotorID = 42;
    public static final int rollerMotorID = 48;
    public static final int transferMotorID = 43;

    //Sensor ID / Ports
    public static final int bpsBeamBreakPort = 3; // TODO: Find which port it lives on

    // Properties
    public static final int transferRPS = 70;
    public static final int rollerRPS = 50;
    public static final int indexerRPS = 80;
    public static final double spinupTime = 0.1;
  }

  public static class ShooterConstants {
    // CANBus IDs
    public static final int leadMotorID = 46;
    public static final int followMotorID = 47;
    public static final int hoodMotorID = 44;

    // Gear Ratios
    public static final double hoodGearRatio = 110.0;

    // Hood Ranges
    public static final double minDegree = 6.0;
    public static final double maxDegree = 40.0;

    public static final double wheelRadius_m = 0.05; //abt 2 in
  }

  public static class TurretConstants {
    // CANBus IDs
    public static final int turretMotorID = 45;
    //public static final int encoderID = 44;
    public static final double turretBaseAirtime_s = 0.0;
    public static final double turretDistAirtime_sPm = 0.0; // Additional airtime per meter of distance to target
    public static final double turretGearRatio = (114.0/11.0)*5.0; //??

    public static final Translation2d turretPos = new Translation2d(-0.133,-0.133);
  }

  public static class BasketballConstants {
    // Court is 84 x 50 ft, in WPILib blue-origin field coordinates (measured from the AdvantageScope court model)
    public static final double courtLength_m = 25.6032;
    public static final double courtWidth_m = 15.24;

    // Center of the front face of each backboard (the aim point). Each board spans y 6.756-8.484 m, z 2.823-3.782 m
    public static final Translation3d blueBackboard = new Translation3d(1.226, 7.62, 3.30);
    public static final Translation3d redBackboard = new Translation3d(24.378, 7.62, 3.30);

    // Center of each rim, 0.33 m radius
    public static final Translation3d blueRim = new Translation3d(1.600, 7.62, 3.004);
    public static final Translation3d redRim = new Translation3d(24.003, 7.62, 3.004);
  }

  public static class DrivetrainConstants {
    // Robot Dimensions
    public static final double robotLength_X_in = 29.0;
    public static final double robotWidth_Y_in = 29.0;
    public static final double robotLength_X_m = Units.inchesToMeters(robotLength_X_in);
    public static final double robotWidth_Y_m = Units.inchesToMeters(robotWidth_Y_in);

    // Module Dimensions
    public static final double moduleToModuleLength_X_in = 26.25;
    public static final double moduleToModuleWidth_Y_in = 26.25;
    public static final double moduleToModuleLength_X_m = Units.inchesToMeters(moduleToModuleLength_X_in);
    public static final double moduleToModuleWidth_Y_m = Units.inchesToMeters(moduleToModuleWidth_Y_in);

    // Wheel Specs
    public static final double wheelDiameter_in = 4.0;
    public static final double wheelDiameter_m = Units.inchesToMeters(wheelDiameter_in);
    public static final double wheelRadius_in = wheelDiameter_in / 2.0;
    public static final double wheelRadius_m = Units.inchesToMeters(wheelRadius_in);

    // Drive Gear Ratio Specs
    public static final double driveGearRatio = 6.12;

    // Azimuth Gear Ratio Specs
    public static final double azimuthGearRatio = 150.0 / 7.0;

    // Robot Speed and Rotation Specs
    public static final double maxGroundSpeed_mPs = 0.25;
    public static final double maxRotateSpeed_radPs = maxGroundSpeed_mPs / Math.hypot(moduleToModuleLength_X_m, moduleToModuleWidth_Y_m);
  }
}