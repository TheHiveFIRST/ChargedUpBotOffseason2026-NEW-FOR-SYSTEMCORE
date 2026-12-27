package first.robot.Commands;

import org.wpilib.command2.ParallelDeadlineGroup;

import first.subsystems.Elevator.ElevatorConstants;
import first.subsystems.Elevator.ElevatorSubsystem;
import first.subsystems.RollerSubsystem.RollerSubsystem;

public class IntakeCommand extends ParallelDeadlineGroup {
    public IntakeCommand(RollerSubsystem rollerSubsystem, ElevatorSubsystem elevatorSubsystem) {
        super(
            rollerSubsystem.RollerIntakeCommand(),
            elevatorSubsystem.MoveElevatorToPositionCommand(ElevatorConstants.ELEVATOR_INTAKE_POSITION)
        );
    }
}
