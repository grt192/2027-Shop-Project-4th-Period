package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;


public final class EndEffectorConstants {
  private EndEffectorConstants() {}

  // CAN
  //which systemcore CAN port the roller motors are plugged into (CAN_S0 ... CAN_S4).
  public static final CANPort CAN_PORT = CANPort.CAN_S0;


  //CAN IDs
  public static final int TOP_ROLLER_ID = 0;
  public static final int BOTTOM_ROLLER_ID = 0;

  //motor direction

  //if rollers mounted facing opposite directions, one has to be flipped
  public static final InvertedValue TOP_ROLLER_INVERTED = InvertedValue.CounterClockwise_Positive;
  public static final InvertedValue BOTTOM_ROLLER_INVERTED =
      InvertedValue.CounterClockwise_Positive;

//speeds

  // Duty cycle: -1.0 (full reverse) to 1.0 (full forward)
  public static final double INTAKE_SPEED = 0.5; // held on R2
  public static final double OUTTAKE_SPEED = -0.5; // held on L2 (negative = spit out)

  //safety lims to current
  public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0;
}
