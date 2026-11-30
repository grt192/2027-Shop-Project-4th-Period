package first.robot.mechanisms;

import static first.robot.constants.ElevatorConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;


//elevator: two talonfx motors (leader/follower) that move the end effector up and down
public class Elevator implements Mechanism { //replaced "extends subsystemBade"
  private final CANBus canBus = new CANBus(CAN_PORT);
  private final TalonFX leader = new TalonFX(LEADER_ID, canBus);
  private final TalonFX follower = new TalonFX(FOLLOWER_ID, canBus);

  //control requests are resused every loop
  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final NeutralOut stopRequest = new NeutralOut();

  public Elevator() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    // Brake mode: motors resist turning when they arent told to move so that elevator doesnt free-fall
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = LEADER_INVERTED;

    // PID gains (slot 0). kG + Elevator_Static adds a constant voltage to fight gravity
    config.Slot0.kP = KP;
    config.Slot0.kI = KI;
    config.Slot0.kD = KD;
    config.Slot0.kG = KG;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

    // Safety limits for current and voltage
    config.CurrentLimits
        .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
        .withStatorCurrentLimitEnable(true);
    config.Voltage
        .withPeakForwardVoltage(Volts.of(MAX_VOLTAGE))
        .withPeakReverseVoltage(Volts.of(-MAX_VOLTAGE));

    leader.getConfigurator().apply(config);
    follower.getConfigurator().apply(config);

    // follower copies leader
    follower.setControl(new Follower(LEADER_ID, FOLLOWER_ALIGNMENT));


    //no seperate encoder bc talonfx has a built in encoder that countrs rotations from where its at
    //start: 0, elevator MSUT be at the bottom when the robot runs on
    leader.setPosition(0);
  }

  //current elevator height (in motor rotations from the bottom )
  public double getHeightRotations() {
    return leader.getPosition().getValueAsDouble();
  }

  

  //moves elevator to a heigh and keeps holding it there until antother elevator command takes over
  private Command goToHeight(double targetRotations, String name) {
    return run(coroutine -> {
          leader.setControl(positionRequest.withPosition(targetRotations)); //park = running forwver (motor holds position on its own)
          coroutine.park();
        })
        .named(name);
  }


  //goes to preset heigh (when L1 pressed)
  public Command goHigh() {
    return goToHeight(HIGH_HEIGHT_ROTATIONS, "Elevator.GoHigh");
  }


  //goes to lower preset height on R1
  public Command goLow() {
    return goToHeight(LOW_HEIGHT_ROTATIONS, "Elevator.GoLow");
  }


  //stops driving the motors (brake mode still resists movement)
  //default command = runs whenever no other elevator command is running
  public Command stop() {
    return runRepeatedly(() -> leader.setControl(stopRequest)).named("Elevator.Stop");
  }
}
