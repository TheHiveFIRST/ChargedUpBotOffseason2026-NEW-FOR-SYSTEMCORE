package first.subsystems.RollerSubsystem;

public class RollerConstants {
  public static final double kRollerIntakeSpeed = 1.0; // Speed for intake
  public static final double kRollerOuttakeSpeed = -1.0; // Speed
  public static final double kRollerHoldSpeed = 0.2; // Speed for holding

  public static final int kCurrentThreshold = 10; // Current threshold for detecting a game piece

  

  public static final int kRollerMotorPort = 10; // CAN ID for the roller motor
}
