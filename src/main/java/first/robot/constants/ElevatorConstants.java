package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.hardware.bus.CANPort;

/**
 * Everything about the elevator that might change. EVERY value here is a PLACEHOLDER until
 * someone checks it against the real robot / CAD.
 */
public final class ElevatorConstants {
  private ElevatorConstants() {}

  // ---------------- CAN ----------------
  // TODO: Which Systemcore CAN port the elevator motors are plugged into (CAN_S0 ... CAN_S4).
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  // TODO: Real CAN IDs (check in Phoenix Tuner X). Leader and follower must be DIFFERENT.
  public static final int LEADER_ID = 1;
  public static final int FOLLOWER_ID = 2;

  // ---------------- Motor direction ----------------
  // TODO: Flip to Clockwise_Positive if "up" makes the elevator go down.
  public static final InvertedValue LEADER_INVERTED = InvertedValue.CounterClockwise_Positive;

  // TODO: Aligned = follower spins the same way as the leader. Opposed = the opposite way.
  // If the two motors face each other on the gearbox, this is usually Opposed.
  // CHECK THIS BEFORE ENABLING! If it is wrong, the motors will fight each other.
  public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

  // ---------------- Preset heights ----------------
  // Heights are in MOTOR ROTATIONS measured from the bottom (the robot must start with the
  // elevator all the way down, because that is where the code says "0").
  // TODO: Find the real numbers by moving the elevator by hand and reading the rotations in
  // Phoenix Tuner X.
  public static final double LOW_HEIGHT_ROTATIONS = 0.0;
  public static final double HIGH_HEIGHT_ROTATIONS = 10.0;

  // ---------------- PID + gravity ----------------
  // TODO: Tune these on the real robot. Start small!
  public static final double KP = 1.0; // volts per rotation of error
  public static final double KI = 0.0;
  public static final double KD = 0.0;
  public static final double KG = 0.0; // volts needed to hold the elevator up against gravity

  // ---------------- Safety limits ----------------
  // TODO: Ask a mentor / lead what current limit to use.
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
  // TODO: Max voltage the elevator is allowed to use (lower = slower + safer while testing).
  public static final double MAX_VOLTAGE = 6.0;
}
