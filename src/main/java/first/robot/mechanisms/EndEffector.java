package first.robot.mechanisms;

import static first.robot.constants.EndEffectorConstants.*;
import static org.wpilib.units.Units.Amps;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** The end effector: two rollers, each with its own TalonFX, spinning the same way. */
public class EndEffector implements Mechanism {
  private final CANBus canBus = new CANBus(CAN_PORT);
  private final TalonFX topRoller = new TalonFX(TOP_ROLLER_ID, canBus);
  private final TalonFX bottomRoller = new TalonFX(BOTTOM_ROLLER_ID, canBus);

  // One request per motor (same idea as flywheelDutyCycleOut in the shooter project).
  private final DutyCycleOut topRequest = new DutyCycleOut(0);
  private final DutyCycleOut bottomRequest = new DutyCycleOut(0);

  public EndEffector() {
    TalonFXConfiguration topConfig = new TalonFXConfiguration();
    topConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    topConfig.MotorOutput.Inverted = TOP_ROLLER_INVERTED;
    topConfig.CurrentLimits
        .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
        .withStatorCurrentLimitEnable(true);
    topRoller.getConfigurator().apply(topConfig);

    TalonFXConfiguration bottomConfig = new TalonFXConfiguration();
    bottomConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    bottomConfig.MotorOutput.Inverted = BOTTOM_ROLLER_INVERTED;
    bottomConfig.CurrentLimits
        .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
        .withStatorCurrentLimitEnable(true);
    bottomRoller.getConfigurator().apply(bottomConfig);
  }

  /** Sets both rollers to the same speed (-1.0 to 1.0). */
  private void setRollers(double speed) {
    topRoller.setControl(topRequest.withOutput(speed));
    bottomRoller.setControl(bottomRequest.withOutput(speed));
  }

  /** Spins both rollers inward. Runs until cancelled (we bind it with whileTrue on R2). */
  public Command intake() {
    return run(coroutine -> {
          setRollers(INTAKE_SPEED);
          coroutine.park(); // keep running until the button is released
        })
        .named("EndEffector.Intake");
  }

  /** Spins both rollers outward to spit the game piece out (bound with whileTrue on L2). */
  public Command outtake() {
    return run(coroutine -> {
          setRollers(OUTTAKE_SPEED);
          coroutine.park();
        })
        .named("EndEffector.Outtake");
  }

  /**
   * Stops both rollers. This is the default command: when you let go of R2 or L2, the intake or
   * outtake command is cancelled and this one takes over, which stops the motors.
   */
  public Command stop() {
    return runRepeatedly(() -> setRollers(0.0)).named("EndEffector.Stop");
  }
}
