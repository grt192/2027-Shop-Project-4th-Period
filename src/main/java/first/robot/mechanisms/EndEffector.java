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

//end effector w/ two rollers each w own talonfx spinning the same way
public class EndEffector implements Mechanism {
  private final CANBus canBus = new CANBus(CAN_PORT);
  private final TalonFX topRoller = new TalonFX(TOP_ROLLER_ID, canBus);
  private final TalonFX bottomRoller = new TalonFX(BOTTOM_ROLLER_ID, canBus);

  // One request per motor 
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


  //btoh rollers to same speed (-1.0 to 1.0)
  private void setRollers(double speed) {
    topRoller.setControl(topRequest.withOutput(speed));
    bottomRoller.setControl(bottomRequest.withOutput(speed));
  }

  //both rollers spin inward (whileTrue on R2)
  public Command intake() {
    return run(coroutine -> {
          setRollers(INTAKE_SPEED);
          coroutine.park(); // keep running until the button is released
        })
        .named("EndEffector.Intake");
  }

  //spins rollers outward 
  //spit game piece out (whileTrue on L2)
  public Command outtake() {
    return run(coroutine -> {
          setRollers(OUTTAKE_SPEED);
          coroutine.park();
        })
        .named("EndEffector.Outtake");
  }

  //stops the rolllers and sets as default command (letting go of r2 or l2, intake/outtake command cancelled and default takes over, stopping the motors)
  public Command stop() {
    return runRepeatedly(() -> setRollers(0.0)).named("EndEffector.Stop");
  }
}
