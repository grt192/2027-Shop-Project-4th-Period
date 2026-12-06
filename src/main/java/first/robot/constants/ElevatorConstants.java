package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.hardware.bus.CANPort;

//everything about the elevator that might change
//EVERY value here is a PLACEHOLDER (TODO) until checked on the real robot / CAD
public final class ElevatorConstants {
  private ElevatorConstants() {}

  // ---------------- CAN ----------------
  //TODO: which systemcore CAN port the elevator motors + CANrange are plugged into (CAN_S0 - CAN_S4)
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  //TODO: real CAN IDs (check in phoenix tuner x), all must be different
  public static final int LEADER_ID = 1;
  public static final int FOLLOWER_ID = 2;
  public static final int CANRANGE_ID = 5;

  // ---------------- motor direction ----------------
  //TODO: flip to Clockwise_Positive if positive voltage makes the elevator go DOWN
  public static final InvertedValue LEADER_INVERTED = InvertedValue.CounterClockwise_Positive;

  //TODO: Aligned = follower spins same way as leader, Opposed = opposite way
  //CHECK BEFORE ENABLING, if wrong the motors fight each other
  public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

  // ---------------- gearing (from CAD) ----------------
  //TODO: motor rotations per drum/sprocket rotation (ex: 5.0 means a 5:1 gearbox)
  public static final double GEAR_RATIO = 5.0;
  //TODO: radius of the drum or sprocket that pulls the elevator up (meters)
  public static final double DRUM_RADIUS_METERS = 0.0254;

  //motor rotations needed to move the elevator 1 meter (calculated, dont edit)
  public static final double MOTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / (2.0 * Math.PI * DRUM_RADIUS_METERS);

  // ---------------- preset heights (meters above home) ----------------
  //TODO: measure on the real robot
  public static final double HOME_HEIGHT = 0.0; //all the way down (L-start position)
  public static final double HUMAN_INTAKE_HEIGHT = 0.30;
  public static final double LOW_SHELF_HEIGHT = 0.45;
  public static final double HIGH_SHELF_HEIGHT = 0.90;

  //TODO: highest the elevator can physically go (meters)
  public static final double MAX_HEIGHT = 1.0;

  //how close (meters) counts as "at the height"
  public static final double HEIGHT_TOLERANCE = 0.02;

  // ---------------- PID + gravity (real robot) ----------------
  //TODO: tune on the real robot (units: volts per meter of error)
  public static final double KP = 20.0;
  public static final double KI = 0.0;
  public static final double KD = 0.0;
  //TODO: volts needed to hold the elevator still against gravity
  public static final double KG = 0.3;

  // ---------------- safety limits ----------------
  //TODO: ask a lead what current limit to use
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
  //TODO: max voltage the elevator can use (lower = slower + safer while testing)
  public static final double MAX_VOLTAGE = 6.0;

  // ---------------- CANrange (time of flight sensor) ----------------
  //TODO: the distance the CANrange reads (meters) when the elevator is at home
  //elevator height = CANrange distance - this offset
  public static final double CANRANGE_HOME_DISTANCE = 0.05;
  //readings weaker than this are ignored (2000 is CTRE's example value)
  public static final double CANRANGE_MIN_SIGNAL_STRENGTH = 2000.0;

  // ---------------- simulation only ----------------
  //TODO: rough weight of everything the elevator lifts (kg)
  public static final double SIM_CARRIAGE_MASS_KG = 4.0;
  //sim PID (the sim doesnt use the talonfx PID, so it has its own)
  public static final double SIM_KP = 40.0;
  public static final double SIM_KD = 0.0;
}