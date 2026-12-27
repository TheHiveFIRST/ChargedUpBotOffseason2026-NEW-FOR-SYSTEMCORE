package first.robot.Commands;

import org.wpilib.command2.ParallelCommandGroup;

import org.wpilib.command2.RunCommand;

import first.robot.GeneralConstants;
import first.subsystems.Drive.DriveSubsystem;
import first.subsystems.Elevator.ElevatorConstants;
import first.subsystems.Elevator.ElevatorSubsystem;


public class MoveToScoreCommand extends ParallelCommandGroup {
    public MoveToScoreCommand (DriveSubsystem driveSubsystem, ElevatorSubsystem elevatorSubsystem) {
        addCommands( 
            elevatorSubsystem.MoveElevatorToPositionCommand(ElevatorConstants.ELEVATOR_HIGH_SCORING_POSITION),
            new RunCommand(() -> driveSubsystem.driveToPos(true, true, GeneralConstants.feildPosCostants.kScoringPose))

        );
    }
}
