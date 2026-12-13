package first.subsystems.RollerSubsystem;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import first.subsystems.RollerSubsystem.RollerConstants;

import com.revrobotics.spark.SparkMax;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.hardware.bus.CANPort;

public class RollerSubsystem extends SubsystemBase {
  // This is how the motor is instanciated in code
  private final SparkMax m_rollerMotor;

  public RollerSubsystem() {
    //This is the constructor for RollerSubsystem. 
    //This runs once when the RollerSubsystem is instanciated for the first time, when you turn the robot on

    // Initialize the SparkMax motor controller on the S0 can loop, 
    // with the ID identified in RollerConstants and a brushless motor type
    m_rollerMotor =
        new SparkMax(CANPort.CAN_S0, RollerConstants.kRollerMotorPort, MotorType.kBrushless);
    m_rollerMotor.configure(
        RollerConfig.RollerMotorConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);
  }

  //These are the methods contained withing RollerSubsystem.

  public void setRollerSpeed(double speed) {
    // Set the speed of the roller motor to a value that is passed in. it can be anywhere from -1 to 1.
    m_rollerMotor.setThrottle(speed);
  }

  // Run the rollers inward to intake the game piece
  public void Intake() {
    // Write code here to set the roller motor to intake speed defined in RollerConstants.
    setRollerSpeed(RollerConstants.kIntakeSpeed);
   }
   public void Outtake() {
    setRollerSpeed(RollerConstants.kOuttakeSpeed);
   }
   public void Hold() {
    setRollerSpeed(RollerConstants.kSlowIntakeSpeed);
   }
   public void Stop() {
    setRollerSpeed(0);
   }
   public void TurboOuttake() {
    setRollerSpeed(RollerConstants.kTurboOuttake);
   }
  // Write the rest of the methods here. 
  // The RollerSubsystem should be able to intake, outtake, hold a game peice by spinning inwards at a low power, 
  // stop, and do 1 other function of your own design
//Comands
  
//Command that makes the rollerSubsystem intake. Only the run/execute method is defined here.
public Command RollerIntakeCommand() {
    return run(
        () -> {
          Intake();
        });
  }

public Command RollerOuttakeCommand() {
    return run(
        () -> {
          Outtake();
        });
  }

  public Command RollerHoldCommand() {
    return run(
        () -> {
          Hold();
        });
  }

  public Command RollerStopCommand() {
    return run(
        () -> {
          Stop();
        });
  }

  public Command RollerTurboOuttakeCommand() {
    return run(
        () -> {
          TurboOuttake();
        });
  }

  //Write the rest of the commands here. there should be a command for each method.
  //When finished, go to robotContainer to make an instance of rollerSubsystem and integrate it.
}
