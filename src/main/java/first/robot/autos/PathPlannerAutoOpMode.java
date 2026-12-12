// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.autos;

import com.pathplanner.lib.auto.AutoBuilder;
import first.robot.Robot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * Base class for autonomous opmodes that run a PathPlanner auto (a .auto file in
 * deploy/pathplanner/autos). Subclass it, add @Autonomous, and pass the auto's file name (without
 * the extension) to the constructor.
 *
 * <p>This class is not annotated itself, so it does not show up on the Driver Station.
 */
public abstract class PathPlannerAutoOpMode extends PeriodicOpMode {
  private final Command m_autoCommand;

  protected PathPlannerAutoOpMode(Robot robot, String autoName) {
    // Built when the opmode is selected on the DS, so start() stays fast.
    // AutoBuilder is configured in DriveSubsystem, which Robot -> RobotContainer creates first.
    m_autoCommand = AutoBuilder.buildAuto(autoName);
  }

  /** Called once when the robot is enabled. */
  @Override
  public void start() {
    CommandScheduler.getInstance().schedule(m_autoCommand);
  }

  /** Called every loop while enabled. */
  @Override
  public void periodic() {
    CommandScheduler.getInstance().run();
  }

  /** Called when the robot is disabled. */
  @Override
  public void end() {
    m_autoCommand.cancel();
  }
}
