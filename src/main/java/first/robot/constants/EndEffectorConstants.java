package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;

/**
 * Everything about the two-roller end effector that might change. EVERY value here is a
 * PLACEHOLDER until someone checks it against the real robot / CAD.
 */
public final class EndEffectorConstants {
  private EndEffectorConstants() {}

  // ---------------- CAN ----------------
  // TODO: Which Systemcore CAN port the roller motors are plugged into (CAN_S0 ... CAN_S4).
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  // TODO: Real CAN IDs (check in Phoenix Tuner X). Must not match any other motor.
  public static final int TOP_ROLLER_ID = 3;
  public static final int BOTTOM_ROLLER_ID = 4;

  // ---------------- Motor direction ----------------
  // TODO: Set each one so that INTAKE_SPEED pulls the game piece IN.
  // Both rollers should spin the same way, so if the motors are mounted facing opposite
  // directions, one of these needs to be flipped.
  public static final InvertedValue TOP_ROLLER_INVERTED = InvertedValue.CounterClockwise_Positive;
  public static final InvertedValue BOTTOM_ROLLER_INVERTED =
      InvertedValue.CounterClockwise_Positive;

  // ---------------- Speeds ----------------
  // Duty cycle: -1.0 (full reverse) to 1.0 (full forward).
  // TODO: Tune these on the real robot.
  public static final double INTAKE_SPEED = 0.5; // held on R2
  public static final double OUTTAKE_SPEED = -0.5; // held on L2 (negative = spit out)

  // ---------------- Safety limits ----------------
  // TODO: Ask a mentor / lead what current limit to use.
  public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0;
}
