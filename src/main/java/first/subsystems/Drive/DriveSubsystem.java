// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.subsystems.Drive;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryTable;

import first.subsystems.Drive.SysId.Drivetrain_SysId;
import first.subsystems.Vision.VisionSubsystem;

public class DriveSubsystem extends SubsystemBase {
  // Create MAXSwerveModules
  private final MAXSwerveModule m_frontLeft =
      new MAXSwerveModule(
          DriveConstants.kFrontLeftDrivingCanId,
          DriveConstants.kFrontLeftTurningCanId,
          DriveConstants.kFrontLeftChassisAngularOffset);

  private final MAXSwerveModule m_frontRight =
      new MAXSwerveModule(
          DriveConstants.kFrontRightDrivingCanId,
          DriveConstants.kFrontRightTurningCanId,
          DriveConstants.kFrontRightChassisAngularOffset);

  private final MAXSwerveModule m_rearLeft =
      new MAXSwerveModule(
          DriveConstants.kRearLeftDrivingCanId,
          DriveConstants.kRearLeftTurningCanId,
          DriveConstants.kBackLeftChassisAngularOffset);

  private final MAXSwerveModule m_rearRight =
      new MAXSwerveModule(
          DriveConstants.kRearRightDrivingCanId,
          DriveConstants.kRearRightTurningCanId,
          DriveConstants.kBackRightChassisAngularOffset);


  private final Drivetrain_SysId m_sysId = new Drivetrain_SysId(
      m_frontLeft.getDrivingSpark(),
      m_rearLeft.getDrivingSpark(),
      m_frontRight.getDrivingSpark(),
      m_rearRight.getDrivingSpark(),
      this
  );

  public static boolean isSlowMode = false;

  // The gyro sensor (SystemCore onboard IMU)
  private final OnboardIMU m_gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

  private final PIDController m_headingPID = new PIDController(0.12, 0, 0.01);

  public static boolean atPos = false;
  public static boolean atHeading = false;
  
  private final VisionSubsystem m_vision;

  private final TelemetryTable visionTelemetry =
    Telemetry.getTable("Vision");
  private final TelemetryTable odometryTelemetry =
    Telemetry.getTable("Odometry");
  private final TelemetryTable odoPlusVisionTelemetry =
    Telemetry.getTable("OdometryAndVision");
  private final TelemetryTable PathplannerTelemetry =
    Telemetry.getTable("pathplanner");
  private final TelemetryTable imuTelemetry =
    Telemetry.getTable("imu");
  
  private static Pose2d TargetPosition = new Pose2d(0, 0, new Rotation2d().fromDegrees(0));

  // PoseEstimator combines wheel odometry with vision measurements
  private final SwerveDrivePoseEstimator m_poseEstimator =
      new SwerveDrivePoseEstimator(
          DriveConstants.kDriveKinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
          },
          new Pose2d());

  private final SwerveDrivePoseEstimator m_poseEstimatorWVision =
      new SwerveDrivePoseEstimator(
          DriveConstants.kDriveKinematics,
          m_gyro.getRotation2d(),
          new SwerveModulePosition[] {
            m_frontLeft.getPosition(),
            m_frontRight.getPosition(),
            m_rearLeft.getPosition(),
            m_rearRight.getPosition()
          },
          new Pose2d());

  /** Creates a new DriveSubsystem. */
  public DriveSubsystem() {
    zeroHeading();
    resetOdometry(new Pose2d(0, 0, new Rotation2d(0)));

    m_vision = new VisionSubsystem(
        (pose, timestamp, stdDevs) -> {
            addVisionMeasurement(pose, timestamp, stdDevs);
        }
    );

    // Configure PathPlanner's AutoBuilder last, after everything it depends on exists.
    try {
      RobotConfig config = RobotConfig.fromGUISettings();

      AutoBuilder.configure(
          this::getPose, // Robot pose supplier
          this::resetOdometry, // Called at the start of an auto with a starting pose
          this::getRobotRelativeVelocities, // MUST be robot relative
          (velocities, feedforwards) -> driveRobotRelative(velocities),
          new PPHolonomicDriveController(
              new PIDConstants(2, 0.0, 0.0), // Translation PID
              new PIDConstants(1, 0.0, 0.0)), // Rotation PID
          config,
          // Flip paths for the red alliance. Compared by name so it doesn't depend on the
          // enum constant style (Red vs RED).
          () ->
              MatchState.getAlliance()
                  .map(a -> a.name().equalsIgnoreCase("red"))
                  .orElse(false),
          this);
    } catch (Exception e) {
      // Usually a missing or invalid deploy/pathplanner/settings.json
      e.printStackTrace();
    }
  }

  @Override
  public void periodic() {
    // Update the pose estimator with wheel encoders and gyro
   
    m_poseEstimator.update(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
        });
    m_poseEstimatorWVision.update(m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
        });
    m_vision.periodic();    
    addVisionMeasurement(
      m_vision.getLatestVisionPose(),
     m_vision.getLatestVisionTimestamp(),
     m_vision.getEstimationStdDevs());


     

// Drivetrain telemetry
    

    // Vision telemetry
    

    visionTelemetry.log(
        "Pose",
        m_vision.getLatestVisionPose());

    odometryTelemetry.log(
        "Pose",
        m_poseEstimator.getEstimatedPosition());
    odoPlusVisionTelemetry.log(
        "Pose", 
      m_poseEstimatorWVision.getEstimatedPosition());
    PathplannerTelemetry.log( "pathPose",
      AutoBuilder.getCurrentPose()
      );

    imuTelemetry.log("roll", m_gyro.getAngleX());
    imuTelemetry.log("pitch", m_gyro.getAngleY());

    
      
  }

  public Pose2d getEstimatedPose() {
    return m_poseEstimator.getEstimatedPosition();
  }

  public Pose2d getLatestVisionPose() {
    return m_vision.getLatestVisionPose();
  }


  /**
   * Passes a vision pose measurement into the pose estimator.
   * Matches the Vision.EstimateConsumer functional interface.
   */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    // Reject vision updates if spinning faster than 720 deg/s
    if (Math.abs(getTurnRate()) > 720) {
      return;
    }

    m_poseEstimatorWVision.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /**
   * Returns the currently-estimated pose of the robot.
   *
   * @return The pose.
   */
  public Pose2d getPose() {
    return m_poseEstimatorWVision.getEstimatedPosition();
    //return m_vision.getLatestVisionPose();
    //return TargetPosition;
  }

  public Pose2d getVisionOdoPose(){
    return m_poseEstimatorWVision.getEstimatedPosition();
  }

  /**
   * Resets the odometry to the specified pose.
   *
   * @param pose The pose to which to set the odometry.
   */
  public void resetOdometry(Pose2d pose) {
    m_poseEstimator.resetPosition(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
        },
        pose);
    m_poseEstimatorWVision.resetPosition(
        m_gyro.getRotation2d(),
        new SwerveModulePosition[] {
          m_frontLeft.getPosition(),
          m_frontRight.getPosition(),
          m_rearLeft.getPosition(),
          m_rearRight.getPosition()
        },
        pose);
  }

  public void quasistaticForward() {
    m_sysId.quasistaticForward();
  }
  public void quasistaticReverse() {
    m_sysId.quasistaticReverse();
  }

  public void dynamicForward() {
    m_sysId.dynamicForward();
  }
  public void dynamicReverse() {
    m_sysId.dynamicReverse();
  }


  public void drive(
      double xSpeed, double ySpeed, double rot, boolean fieldRelative, boolean slowMode) {
    if (slowMode) {
      xSpeed *= DriveConstants.kSlowModeMultiplier;
      ySpeed *= DriveConstants.kSlowModeMultiplier;
      rot *= DriveConstants.kSlowModeMultiplier;
    }
    //Tip correction
    double Pitch = m_gyro.getAngleX();
    double Roll = m_gyro.getAngleY();
    //Because the systemcore is upside down on our robot, the roll is inverted, so we need to adjust it
    double AdjustedRoll;
    if (Roll > 0) {
      AdjustedRoll = Roll-Math.PI;
    } else {
      AdjustedRoll = Roll+Math.PI;
    }
    
    
    double PitchCorrection;
    double RollCorrection;

    //drives at full power if the robot crosses a certain pitch or roll threshold, to prevent tipping over. 
    //it is set to twice the max speed so that it will still drive at max power even if the joystick inputs are opposing it.

    if (Pitch < DriveConstants.kPitchPositiveThreshold && Pitch > DriveConstants.kPitchNegativeThreshold) {
      PitchCorrection = 0; 
    } else {
      PitchCorrection = 2 * Math.signum(Pitch) * DriveConstants.kMaxSpeedMetersPerSecond;
    }

    if (AdjustedRoll < DriveConstants.kRollPositiveThreshold && AdjustedRoll > DriveConstants.kRollNegativeThreshold) {
      RollCorrection = 0;
    } else {
      RollCorrection = 2 * Math.signum(AdjustedRoll)* DriveConstants.kMaxSpeedMetersPerSecond;
    }
  //6ish degrees of deadband

    double xSpeedDelivered = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double ySpeedDelivered = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double rotDelivered = rot * DriveConstants.kMaxAngularSpeed;

    ChassisVelocities velocities =
        new ChassisVelocities(xSpeedDelivered, ySpeedDelivered, rotDelivered);

    if (fieldRelative) {
      velocities = velocities.toRobotRelative(m_gyro.getRotation2d());
      
    }

    //since the IMU pitch and roll measurements are robot relative, 
    // we have to apply the antitip corrections after the 
    // field centric inputs are converted to robot centric
    ChassisVelocities antiTipVelocities 
      = new ChassisVelocities(velocities.vx - RollCorrection, 
        velocities.vy + PitchCorrection, 
        velocities.omega);

    SwerveModuleVelocity[] moduleVelocities =
        DriveConstants.kDriveKinematics.toSwerveModuleVelocities(antiTipVelocities);
    moduleVelocities =
        SwerveDriveKinematics.desaturateWheelVelocities(
            moduleVelocities, DriveConstants.kMaxSpeedMetersPerSecond);

    m_frontLeft.setDesiredState(moduleVelocities[0]);
    m_frontRight.setDesiredState(moduleVelocities[1]);
    m_rearLeft.setDesiredState(moduleVelocities[2]);
    m_rearRight.setDesiredState(moduleVelocities[3]);
  }

  /** Robot-relative chassis velocities (m/s, rad/s), as PathPlanner needs them. */
  public ChassisVelocities getRobotRelativeVelocities() {
    return DriveConstants.kDriveKinematics.toChassisVelocities(
        m_frontLeft.getState(),
        m_frontRight.getState(),
        m_rearLeft.getState(),
        m_rearRight.getState());
  }

  /** Drives from robot-relative velocities in m/s and rad/s (not normalized like drive()). */
  public void driveRobotRelative(ChassisVelocities velocities) {
    // setModuleStates already desaturates and sends each module its target.
    setModuleStates(DriveConstants.kDriveKinematics.toSwerveModuleVelocities(velocities));
  }

  public void driveHeadingLock(
      double xSpeed,
      double ySpeed,
      boolean fieldRelative,
      boolean slowMode,
      Rotation2d targetHeading) {
    m_headingPID.setSetpoint(targetHeading.getDegrees());
    m_headingPID.setTolerance(1.5);
    atHeading = m_headingPID.atSetpoint();
    double rot = m_headingPID.calculate(m_gyro.getRotation2d().getDegrees());
    rot = Math.min(1.0, Math.max(-1.0, rot));

    if (atHeading) {
      drive(xSpeed, ySpeed, 0, fieldRelative, slowMode);
    } else {
      drive(xSpeed, ySpeed, rot, fieldRelative, slowMode);
    }
  }
  public void setTargetPos() {
    TargetPosition = getPose();
  }

  public void driveToPos(
      double xTarget,
      double yTarget,
      boolean fieldRelative,
      boolean slowMode,
      Rotation2d targetHeading) {
    m_headingPID.setSetpoint(targetHeading.getDegrees());
    double xerror = TargetPosition.getX() - getPose().getX();
    double yerror = TargetPosition.getY() - getPose().getY();
    double derror = Math.hypot(xerror, yerror);
    //double xp = 5;
    //ouble yp = 5;
    double dp = 5;
    //double xpower = xerror * xp;
    //double ypower = yerror * yp;
    double dpower = derror * dp;
    double dclamped =Math.clamp(dpower, -1.0, 1.0);
    double rot = m_headingPID.calculate(m_gyro.getRotation2d().getDegrees());
    rot = Math.min(1.0, Math.max(-1.0, rot));
    double xclamped;// = Math.clamp(xpower, -1.0, 1.0);
    double yclamped;// = Math.clamp(ypower, -1.0, 1.0);
    m_headingPID.setTolerance(2);
    atHeading = m_headingPID.atSetpoint();

    atPos = Math.sqrt((xerror * xerror + yerror * yerror)) < 0.01;
    if (!atPos) {
      xclamped = dclamped * (xerror / derror);
      yclamped = dclamped * (yerror / derror);
    } else {
      xclamped = 0;
      yclamped = 0;
    }

    if (atPos && atHeading) {
      setX();
    } else {
      drive(xclamped, yclamped, rot, true, slowMode);
    }
  }

  /** Sets the wheels into an X formation to prevent movement. */
  public void setX() {
    m_frontLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
    m_frontRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearLeft.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(-45)));
    m_rearRight.setDesiredState(new SwerveModuleVelocity(0, Rotation2d.fromDegrees(45)));
  }

  /** Sets the swerve module velocities. */
  public void setModuleStates(SwerveModuleVelocity[] desiredStates) {
    desiredStates =
        SwerveDriveKinematics.desaturateWheelVelocities(
            desiredStates, DriveConstants.kMaxSpeedMetersPerSecond);
    m_frontLeft.setDesiredState(desiredStates[0]);
    m_frontRight.setDesiredState(desiredStates[1]);
    m_rearLeft.setDesiredState(desiredStates[2]);
    m_rearRight.setDesiredState(desiredStates[3]);
  }

  /** Resets the drive encoders to currently read a position of 0. */
  public void resetEncoders() {
    m_frontLeft.resetEncoders();
    m_rearLeft.resetEncoders();
    m_frontRight.resetEncoders();
    m_rearRight.resetEncoders();
  }

  /** Zeroes the heading of the robot. */
  public void zeroHeading() {
    m_gyro.resetYaw();
    
  }

  

  /** Returns the heading of the robot in degrees, from -180 to 180. */
  public double getHeading() {
    return m_gyro.getRotation2d().getDegrees();
  }

  /** Returns the turn rate of the robot in degrees per second. */
  public double getTurnRate() {
    return Math.toDegrees(m_gyro.getGyroRateZ()) * (DriveConstants.kGyroReversed ? -1.0 : 1.0);
  }
}