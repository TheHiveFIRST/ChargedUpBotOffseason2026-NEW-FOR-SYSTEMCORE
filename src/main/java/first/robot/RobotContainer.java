// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import first.robot.GeneralConstants.OIConstants;
import first.subsystems.Drive.DriveSubsystem;
import first.subsystems.RollerSubsystem.RollerSubsystem;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.JoystickButton;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;

/*
 * This class is where the bulk of the robot should be declared.  Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls).  Instead, the structure of the robot
 * (including subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
/*
Warning: do not change anything in this file, 
other than to instanciate subsystem objects 
and add button bindings/default commands for them.
*/

  // The robot's subsystems
  private final DriveSubsystem m_robotDrive = new DriveSubsystem();
  private final RollerSubsystem m_RollerSubsystem = new RollerSubsystem();
  //initialize any other subsystems here

  // The driver's controller
  private final CommandXboxController m_driverController =
      new CommandXboxController(OIConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    //This is the constructor.
    // Configure the button bindings
    configureButtonBindings();

    // Configure default commands
    m_robotDrive.setDefaultCommand(m_robotDrive.driveCommand(
         // The left stick controls translation of the robot.
        // Turning is controlled by the X axis of the right stick.
                    -MathUtil.applyDeadband(
                        m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(
                        -m_driverController.getLeftY(), OIConstants.kDriveDeadband),
                    -MathUtil.applyDeadband(
                        m_driverController.getRightX(), OIConstants.kDriveDeadband),
                    true,
                    true)
            
    );
       
    //Set default commands for other subsystems here
    m_RollerSubsystem.setDefaultCommand(m_RollerSubsystem.RollerStopCommand());
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link org.wpilib.driverstation.GenericHID} or one of its subclasses ({@link
   * org.wpilib.driverstation.Joystick} or {@link XboxController}), and then calling passing it to a
   * {@link JoystickButton}.
   */
  private void configureButtonBindings() {
    // drive subsystem button bindings
    m_driverController.y().onTrue(m_robotDrive.zeroHeadingCommand());
    m_driverController.x().whileTrue(m_robotDrive.setXCommand());
    m_driverController.a().whileTrue(m_RollerSubsystem.RollerIntakeCommand());
    m_driverController.b().whileTrue(m_RollerSubsystem.RollerOuttakeCommand());
    m_driverController.leftTrigger().whileTrue(m_RollerSubsystem.RollerHoldCommand());
    m_driverController.rightTrigger().whileTrue(m_RollerSubsystem.RollerTurboOuttakeCommand());
    //Put button bindings for commands for other subsystems here.
    //Every loop of code, the command scheduler will check which buttons are pressed
    //in order to determine which command to run for each subsystem
    //if no buttons bound to a command for a subsystem are pressed, it runs the default command for tha subsystem
    //You can bind commands from different subsystems to the same button

    

    
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
}
