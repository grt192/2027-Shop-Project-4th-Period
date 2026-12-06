package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;

//everything about the two-roller end effector that might change
//EVERY value here is a PLACEHOLDER (TODO) until checked on the real robot / CAD
public final class RollerConstants {
  private RollerConstants() {}

  // ---------------- CAN ---------------- 
  //TODO: which systemcore CAN port the roller motors are plugged into (CAN_S0 - CAN_S4)
  public static final CANPort CAN_PORT = CANPort.CAN_S0;

  //TODO: real CAN IDs (check in phoenix tuner x), cant match any other device
  public static final int TOP_ROLLER_ID = 3;
  public static final int BOTTOM_ROLLER_ID = 4;

  // ---------------- motor direction ----------------
  //TODO: set each one so INTAKE_VOLTAGE pulls the game piece IN
  //both rollers spin the same way, so if the motors face opposite directions flip one
  public static final InvertedValue TOP_ROLLER_INVERTED = InvertedValue.CounterClockwise_Positive;
  public static final InvertedValue BOTTOM_ROLLER_INVERTED =
      InvertedValue.CounterClockwise_Positive;

  // ---------------- speeds (volts, -12 to 12) ----------------
  //TODO: tune on the real robot
  public static final double INTAKE_VOLTAGE = 6.0;
  public static final double OUTTAKE_VOLTAGE = -6.0; //negative = spit out

  // ---------------- safety limits ----------------
  //TODO: ask a lead what current limit to use
  public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0;

  // ---------------- simulation only ----------------
  //TODO: motor rotations per roller rotation
  public static final double SIM_GEAR_RATIO = 3.0;
  //how hard the roller is to spin up (kg*m^2), small number for a light roller
  public static final double SIM_MOI = 0.001;
}