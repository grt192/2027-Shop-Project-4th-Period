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

/**
 * The elevator: two TalonFX motors (a leader and a follower) that move the end effector up and
 * down.
 *
 * <p>2027 note: this "implements Mechanism" (Commands v3). It used to be "extends SubsystemBase"
 * in Commands v2.
 */
public class Elevator implements Mechanism {
  private final CANBus canBus = new CANBus(CAN_PORT);
  private final TalonFX leader = new TalonFX(LEADER_ID, canBus);
  private final TalonFX follower = new TalonFX(FOLLOWER_ID, canBus);

  // Control requests are reused (not re-created every loop), same as in the shooter project.
  private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
  private final NeutralOut stopRequest = new NeutralOut();

  public Elevator() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    // Brake mode: when the motor isn't being told to move, it resists turning,
    // so the elevator doesn't free-fall.
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = LEADER_INVERTED;

    // PID gains (slot 0). kG + Elevator_Static adds a constant voltage to fight gravity.
    config.Slot0.kP = KP;
    config.Slot0.kI = KI;
    config.Slot0.kD = KD;
    config.Slot0.kG = KG;
    config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

    // Safety limits.
    config.CurrentLimits
        .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
        .withStatorCurrentLimitEnable(true);
    config.Voltage
        .withPeakForwardVoltage(Volts.of(MAX_VOLTAGE))
        .withPeakReverseVoltage(Volts.of(-MAX_VOLTAGE));

    leader.getConfigurator().apply(config);
    follower.getConfigurator().apply(config);

    // The follower copies whatever the leader does.
    follower.setControl(new Follower(LEADER_ID, FOLLOWER_ALIGNMENT));

    // No separate encoder: the TalonFX's built-in encoder counts rotations from wherever it is
    // right now. We call this spot 0, so the elevator MUST be at the bottom when the robot turns on.
    leader.setPosition(0);
  }

  /** Current elevator height, in motor rotations from the bottom. */
  public double getHeightRotations() {
    return leader.getPosition().getValueAsDouble();
  }

  /**
   * Moves the elevator to a height and keeps holding it there until another elevator command
   * takes over.
   */
  private Command goToHeight(double targetRotations, String name) {
    return run(coroutine -> {
          leader.setControl(positionRequest.withPosition(targetRotations));
          // park() = "I'm done changing things, just stay running." The motor controller keeps
          // holding the position on its own, so we don't need a loop here.
          coroutine.park();
        })
        .named(name);
  }

  /** Go to the high preset (bound to L1). */
  public Command goHigh() {
    return goToHeight(HIGH_HEIGHT_ROTATIONS, "Elevator.GoHigh");
  }

  /** Go to the low preset (bound to R1). */
  public Command goLow() {
    return goToHeight(LOW_HEIGHT_ROTATIONS, "Elevator.GoLow");
  }

  /**
   * Stops driving the motors (brake mode still resists movement). Used as the default command,
   * which runs whenever no other elevator command is running.
   *
   * <p>2027 note: runRepeatedly() is what used to be run() in Commands v2.
   */
  public Command stop() {
    return runRepeatedly(() -> leader.setControl(stopRequest)).named("Elevator.Stop");
  }
}
