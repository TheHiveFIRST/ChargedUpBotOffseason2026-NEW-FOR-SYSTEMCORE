// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package first.robot;

import org.wpilib.command2.CommandScheduler;
import org.wpilib.framework.OpModeRobot;

public class Robot extends OpModeRobot {

  private RobotContainer m_robotContainer;
  public CommandScheduler m_commandScheduler = CommandScheduler.getInstance();

  public Robot() {
    m_robotContainer = new RobotContainer();
    //lily ladybug: "Now where did that benny bee go? He owes me money. Probably hiding under a swerve module object"
  }

  /** This function is called periodically during all modes. */
  @Override
  public void robotPeriodic() {
    

  }

  /** This function is run once each time the robot enters autonomous mode. */
  @Override
  public void driverStationConnected() {}

  /** This function is called periodically during autonomous. */
  @Override
  public void nonePeriodic() {}

  /** This function is called once each time the robot enters teleoperated mode. */
}
