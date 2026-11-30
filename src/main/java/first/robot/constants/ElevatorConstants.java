package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.hardware.bus.CANPort;

public final class ElevatorConstants {
  private ElevatorConstants() {}

  //CAN
  //which systemcore CAN port the roller motors are plugged into (CAN_S0 ... CAN_S4).
 
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  //can ids
  public static final int LEADER_ID = 1;
  public static final int FOLLOWER_ID = 2;

  // -direction of motor
  //direction of motor (flip to Clockwise position if "up makes elevator go down")
  public static final InvertedValue LEADER_INVERTED = InvertedValue.CounterClockwise_Positive;

  // Aligned = follower spins the same way as the leader,  Opposed = the opposite way
  // If the two motors face each other on the gearbox ==>  Opposed
  public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

  // preset heights
  // Heights = MOTOR ROTATIONS measured from the bottom 
  // the robot must start with the elevator all the way down, because that is where the code says "0")
  //HOW TO CALCULATE? is it js guess and check
  public static final double LOW_HEIGHT_ROTATIONS = 0.0;
  public static final double HIGH_HEIGHT_ROTATIONS = 10.0;


  //PID and gravity (kg)

  public static final double KP = 1.0; // volts per rotation of error
  public static final double KI = 0.0;
  public static final double KD = 0.0;
  public static final double KG = 0.0; // volts needed to hold the elevator up against gravity

  //safety limits
  //current limit
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
 
  //max voltage elevator can use
  //lower = slower
  public static final double MAX_VOLTAGE = 6.0;
}
