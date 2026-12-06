package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import org.wpilib.hardware.bus.CANPort;

public final class ElevatorConstants {
  private ElevatorConstants() {}

//CAN:

  //systemcore CAN port for the elevator motors
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  //CAN IDs 
  public static final int LEADER_ID = 1;
  public static final int FOLLOWER_ID = 2;
  public static final int CANRANGE_ID = 5;



//MOTOR DIRECTION
  //flip to Clocjwise_Positivie if postitive volt makes the elevator go down
  public static final InvertedValue LEADER_INVERTED = InvertedValue.CounterClockwise_Positive;


  //aligned = follower spins same way
  //or opposed
  public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

  // gearing (from CAD?)
  // motor rotations per drum/sprocket rotation (ex: 5.0 means a 5:1 gearbox)
  public static final double GEAR_RATIO = 5.0;

  // radius of the drum or sprocket that pulls the elevator up (in meters)
  public static final double DRUM_RADIUS_METERS = 0.0254;

  //motor rotations needed to move the elevator 1 meter (calculated, dont edit)
  public static final double MOTOR_ROTATIONS_PER_METER =
      GEAR_RATIO / (2.0 * Math.PI * DRUM_RADIUS_METERS);


  // PRESET HEIGHTS (meters above home)
  public static final double HOME_HEIGHT = 0.0; //all the way down
  public static final double HUMAN_INTAKE_HEIGHT = 0.30;
  public static final double LOW_SHELF_HEIGHT = 0.45;
  public static final double HIGH_SHELF_HEIGHT = 0.90;

  //highest the elevator can physically go (meters)
  public static final double MAX_HEIGHT = 1.0;

  //height tolerance
  public static final double HEIGHT_TOLERANCE = 0.02;

  // PID  and gravity for tuning:
  // volts per meter of error
  public static final double KP = 20.0;
  public static final double KI = 0.0;
  public static final double KD = 0.0;
  //gravity
  public static final double KG = 0.3;

  // SAFETY LIMITS:
  public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
  // max voltage the elevator can use 
  public static final double MAX_VOLTAGE = 6.0;

  //CANrange (for the time of flight sensor):

  //the distance the CANrange reads (meters) when the elevator is at home
  //elevator height = CANrange distance - this offset
  public static final double CANRANGE_HOME_DISTANCE = 0.05;
  //readings weaker than this are ignored (2000 is CTRE's example value)
  public static final double CANRANGE_MIN_SIGNAL_STRENGTH = 2000.0;

  // FOR SIMULATION ONLY:
  //rough weight of everything the elevator lifts (kg)
  public static final double SIM_CARRIAGE_MASS_KG = 4.0;
  //sim PID (the sim doesnt use the talonfx PID, so it has its own)
  public static final double SIM_KP = 40.0;
  public static final double SIM_KD = 0.0;
}