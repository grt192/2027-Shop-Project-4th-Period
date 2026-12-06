package first.robot.mechanisms.elevator;

import static first.robot.constants.ElevatorConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

//real elevator hardware: two talonfx motors (leader + follower) and a CANrange
public class ElevatorIOTalonFX implements ElevatorIO {
  private final CANBus canBus = new CANBus(CAN_PORT);
  private final TalonFX leader = new TalonFX(LEADER_ID, canBus);
  private final TalonFX follower = new TalonFX(FOLLOWER_ID, canBus);
  private final CANrange canrange = new CANrange(CANRANGE_ID, canBus);

  //control requests are reused every loop
  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final NeutralOut stopRequest = new NeutralOut();

  //status signals = values the devices send back to us
  private final BaseStatusSignal height = leader.getPosition();
  private final BaseStatusSignal velocity = leader.getVelocity();
  private final BaseStatusSignal appliedVolts = leader.getMotorVoltage();
  private final BaseStatusSignal leaderCurrent = leader.getStatorCurrent();
  private final BaseStatusSignal followerCurrent = follower.getStatorCurrent();
  private final BaseStatusSignal canrangeDistance = canrange.getDistance();
  private final BaseStatusSignal canrangeSignalStrength = canrange.getSignalStrength();

  public ElevatorIOTalonFX() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    //brake mode so the elevator doesnt free-fall when stopped
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = LEADER_INVERTED;

    //makes the encoder read in METERS of elevator height instead of motor rotations
    config.Feedback.SensorToMechanismRatio = MOTOR_ROTATIONS_PER_METER;

    //PID gains (slot 0), kG + Elevator_Static adds constant voltage to fight gravity
    config.Slot0.kP = KP;
    config.Slot0.kI = KI;
    config.Slot0.kD = KD;
    config.Slot0.kG = KG;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

    //safety limits for current and voltage
    config.CurrentLimits
        .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
        .withStatorCurrentLimitEnable(true);
    config.Voltage
        .withPeakForwardVoltage(Volts.of(MAX_VOLTAGE))
        .withPeakReverseVoltage(Volts.of(-MAX_VOLTAGE));

    leader.getConfigurator().apply(config);
    follower.getConfigurator().apply(config);

    //follower copies the leader
    follower.setControl(new Follower(LEADER_ID, FOLLOWER_ALIGNMENT));

    //CANrange setup: ignore weak readings
    CANrangeConfiguration canrangeConfig = new CANrangeConfiguration();
    canrangeConfig.ProximityParams.MinSignalStrengthForValidMeasurement =
        CANRANGE_MIN_SIGNAL_STRENGTH;
    canrange.getConfigurator().apply(canrangeConfig);

    //start at home until the CANrange gives us a real reading
    leader.setPosition(HOME_HEIGHT);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    //refresh all signals at once, isOK() tells us if the device answered
    inputs.leaderConnected =
        BaseStatusSignal.refreshAll(height, velocity, appliedVolts, leaderCurrent).isOK();
    inputs.followerConnected = BaseStatusSignal.refreshAll(followerCurrent).isOK();
    inputs.canrangeConnected =
        BaseStatusSignal.refreshAll(canrangeDistance, canrangeSignalStrength).isOK();

    inputs.heightMeters = height.getValueAsDouble();
    inputs.velocityMetersPerSec = velocity.getValueAsDouble();
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.leaderCurrentAmps = leaderCurrent.getValueAsDouble();
    inputs.followerCurrentAmps = followerCurrent.getValueAsDouble();

    //CANrange measures distance to the elevator, subtract the home distance to get height
    inputs.canrangeHeightMeters = canrangeDistance.getValueAsDouble() - CANRANGE_HOME_DISTANCE;
    inputs.canrangeValid =
        inputs.canrangeConnected
            && canrangeSignalStrength.getValueAsDouble() >= CANRANGE_MIN_SIGNAL_STRENGTH;
  }

  @Override
  public void setTargetHeight(double heightMeters) {
    leader.setControl(positionRequest.withPosition(heightMeters));
  }

  @Override
  public void stop() {
    leader.setControl(stopRequest);
  }

  @Override
  public void resetHeight(double heightMeters) {
    leader.setPosition(heightMeters);
  }
}