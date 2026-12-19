
package first.subsystems.Drive.SysId;

import com.revrobotics.spark.SparkMax;

import org.wpilib.command2.Command;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;

import org.wpilib.sysid.SysIdRoutineLog;

import org.wpilib.units.Units;
import org.wpilib.units.measure.Voltage;

public class Drivetrain_SysId {

    private final SparkMax leftFront;
    private final SparkMax leftBack;

    private final SparkMax rightFront;
    private final SparkMax rightBack;

    private final SysIdRoutine routine;

    public Drivetrain_SysId(
        SparkMax leftFront,
        SparkMax leftBack,
        SparkMax rightFront,
        SparkMax rightBack,
        Subsystem drivetrain
    ) {

        this.leftFront = leftFront;
        this.leftBack = leftBack;

        this.rightFront = rightFront;
        this.rightBack = rightBack;

        routine = new SysIdRoutine(
            new SysIdRoutine.Config(),
            new SysIdRoutine.Mechanism(
                this::voltageDrive,
                this::logMotors,
                drivetrain,
                "Drivetrain"
            )
        );
    }

    // Apply voltage to all drivetrain motors
    private void voltageDrive(Voltage voltage) {

        double volts = voltage.in(Units.Volts);

        leftFront.setVoltage(volts);
        leftBack.setVoltage(volts);

        rightFront.setVoltage(volts);
        rightBack.setVoltage(volts);
    }

    // Log drivetrain motor measurements
    
    private void logMotors(SysIdRoutineLog log) {

        log.motor("left-front")
            .voltage(Units.Volts.of(
                leftFront.getAppliedOutput().get()
                    * leftFront.getBusVoltage().get()
            ))
            .angularPosition(Units.Rotations.of(
                leftFront.getEncoder().getPosition().get()
            ))
            .angularVelocity(Units.RotationsPerSecond.of(
                leftFront.getEncoder().getVelocity().get() / 60.0
            ));

        log.motor("left-back")
            .voltage(Units.Volts.of(
                leftBack.getAppliedOutput().get()
                    * leftBack.getBusVoltage().get()
            ))
            .angularPosition(Units.Rotations.of(
                leftBack.getEncoder().getPosition().get()
            ))
            .angularVelocity(Units.RotationsPerSecond.of(
                leftBack.getEncoder().getVelocity().get() / 60.0
            ));

        log.motor("right-front")
            .voltage(Units.Volts.of(
                rightFront.getAppliedOutput().get()
                    * rightFront.getBusVoltage().get()
            ))
            .angularPosition(Units.Rotations.of(
                rightFront.getEncoder().getPosition().get()
            ))
            .angularVelocity(Units.RotationsPerSecond.of(
                rightFront.getEncoder().getVelocity().get() / 60.0
            ));

        log.motor("right-back")
            .voltage(Units.Volts.of(
                rightBack.getAppliedOutput().get()
                    * rightBack.getBusVoltage().get()
            ))
            .angularPosition(Units.Rotations.of(
                rightBack.getEncoder().getPosition().get()
            ))
            .angularVelocity(Units.RotationsPerSecond.of(
                rightBack.getEncoder().getVelocity().get() / 60.0
            ));
    }


    // SysId commands

    public Command quasistaticForward() {
        return routine.quasistatic(SysIdRoutine.Direction.FORWARD);
    }

    public Command quasistaticReverse() {
        return routine.quasistatic(SysIdRoutine.Direction.REVERSE);
    }

    public Command dynamicForward() {
        return routine.dynamic(SysIdRoutine.Direction.FORWARD);
    }

    public Command dynamicReverse() {
        return routine.dynamic(SysIdRoutine.Direction.REVERSE);
    }
}
