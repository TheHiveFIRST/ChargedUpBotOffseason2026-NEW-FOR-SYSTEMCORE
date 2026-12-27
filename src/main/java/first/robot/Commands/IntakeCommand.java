package first.robot.Commands;

import org.wpilib.command2.ParallelDeadlineGroup;
import org.wpilib.command2.SequentialCommandGroup;

import first.subsystems.Elevator.ElevatorConstants;
import first.subsystems.Elevator.ElevatorSubsystem;
import first.subsystems.RollerSubsystem.RollerSubsystem;

public class IntakeCommand extends SequentialCommandGroup {
    public IntakeCommand (RollerSubsystem rollerSubsystem, ElevatorSubsystem elevatorSubsystem) {
        addCommands( 
            new ParallelDeadlineGroup(
                elevatorSubsystem.MoveElevatorToPositionCommand(ElevatorConstants.ELEVATOR_INTAKE_POSITION)    
            ).withDeadline(rollerSubsystem.RollerIntakeCommand())
        );
    }
}
