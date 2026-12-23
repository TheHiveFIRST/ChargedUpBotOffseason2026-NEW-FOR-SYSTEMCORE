package first.subsystems.Drive;

import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;

import org.wpilib.math.util.Units;

public final class DriveConstants {
    // Driving Parameters - Note that these are not the maximum capable speeds of
    // the robot, rather the allowed maximum speeds
    public static final double kSlowModeMultiplier =
        0.25; // Multiplier for slow mode speed reduction

    public static final double kMaxSpeedMetersPerSecond = 4.8;
    public static final double kMaxAngularSpeed = 2 * Math.PI; // radians per second

    // Chassis configuration
    public static final double kTrackWidth = Units.inchesToMeters(24.75);
    // Distance between centers of right and left wheels on robot
    public static final double kWheelBase = Units.inchesToMeters(24.75);
    // Distance between front and back wheels on robot
    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(kWheelBase / 2, -kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, kTrackWidth / 2),
            new Translation2d(-kWheelBase / 2, -kTrackWidth / 2));

    // Angular offsets of the modules relative to the chassis in radians
    public static final double kFrontLeftChassisAngularOffset = -Math.PI / 2;
    public static final double kFrontRightChassisAngularOffset = 0;
    public static final double kBackLeftChassisAngularOffset = Math.PI;
    public static final double kBackRightChassisAngularOffset = Math.PI / 2;

    // SPARK MAX CAN IDs
    public static final int kFrontLeftDrivingCanId = 2;
    public static final int kRearLeftDrivingCanId = 4;
    public static final int kFrontRightDrivingCanId = 8;
    public static final int kRearRightDrivingCanId = 6;

    public static final int kFrontLeftTurningCanId = 1;
    public static final int kRearLeftTurningCanId = 3;
    public static final int kFrontRightTurningCanId = 7;
    public static final int kRearRightTurningCanId = 5;

    public static final boolean kGyroReversed = false;


    //TODO: notate which of these corresponds to whihc direction robot tilts in, and tune them
    public static final double kPitchPositiveThreshold = 0.05; // Threshold for positive pitch correction 
    public static final double kPitchNegativeThreshold = -0.05; // Threshold for negative pitch
    public static final double kRollPositiveThreshold = 0.05; // Threshold for positive roll correction
    public static final double kRollNegativeThreshold = -0.05; // Threshold for negative roll
    //PID coefficients
    public static final double HeadingkP = 0.12;
    public static final double HeadingkI = 0.0;
    public static final double HeadingkD = 0.01;
    public static final double HeadingkTolerance = 1.5;

    public static final double DrivekP = 5;
    public static final double DriveTolerance = 0.03;
  }