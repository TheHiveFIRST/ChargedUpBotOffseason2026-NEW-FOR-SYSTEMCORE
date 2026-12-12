// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.autos;

import first.robot.Robot;
import org.wpilib.opmode.Autonomous;

/**
 * Drives 1 m forward while turning 90 degrees at the same time. Runs the PathPlanner auto named
 * "Drive Forward Turn" (deploy/pathplanner/autos/Drive Forward Turn.auto).
 */
@Autonomous(name = "Drive Forward + Turn", group = "PathPlanner")
public class DriveForwardTurnAuto extends PathPlannerAutoOpMode {
  public DriveForwardTurnAuto(Robot robot) {
    super(robot, "New auto");
  }
}