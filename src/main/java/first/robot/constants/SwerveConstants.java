package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Translation2d;

public final class SwerveConstants {
  private SwerveConstants() {}

  // CAN:
  //systemcore CAN port for swerve motors, encoders and pigeon
  public static final CANPort CAN_PORT = CANPort.CAN_S1;

  //pigeon 2 gyro ID
  public static final int PIGEON_ID = 22;

  //module CAN IDs (drive motor, steer motor, CANcoder)
  public static final int FL_DRIVE_ID = 10;
  public static final int FL_STEER_ID = 11;
  public static final int FL_ENCODER_ID = 12;

  public static final int FR_DRIVE_ID = 13;
  public static final int FR_STEER_ID = 14;
  public static final int FR_ENCODER_ID = 15;

  public static final int BL_DRIVE_ID = 16;
  public static final int BL_STEER_ID = 17;
  public static final int BL_ENCODER_ID = 18;

  public static final int BR_DRIVE_ID = 19;
  public static final int BR_STEER_ID = 20;
  public static final int BR_ENCODER_ID = 21;

  //CANcoder offsets (rotations), each wheel should read 0 pointing forward
  public static final double FL_ENCODER_OFFSET = 0.0;
  public static final double FR_ENCODER_OFFSET = 0.0;
  public static final double BL_ENCODER_OFFSET = 0.0;
  public static final double BR_ENCODER_OFFSET = 0.0;

  // MODULE POSITIONS:
  //meters from robot center, +x = forward, +y = left
  public static final Translation2d FL_POSITION = new Translation2d(0.289878, 0.289878);
  public static final Translation2d FR_POSITION = new Translation2d(0.289878, -0.289878);
  public static final Translation2d BL_POSITION = new Translation2d(-0.289878, 0.289878);
  public static final Translation2d BR_POSITION = new Translation2d(-0.289878, -0.289878);

  // GEARING + WHEEL:
  //from module type (last year: L2 drive, kraken x44 steer)
  public static final double DRIVE_GEAR_RATIO = 8.25; //motor rotations per wheel rotation
  public static final double STEER_GEAR_RATIO = 160.0 / 7.0; //motor rotations per module turn
  public static final double WHEEL_RADIUS_METERS = 0.051;

  // MOTOR DIRECTION
  //flip if a motor spins the wrong way
  public static final InvertedValue DRIVE_INVERTED = InvertedValue.CounterClockwise_Positive;
  public static final InvertedValue STEER_INVERTED = InvertedValue.Clockwise_Positive;

  // SPEED LIMITS:
  //max speed (m/s), last year was 3.87
  public static final double MAX_SPEED_METERS_PER_SEC = 3.87;
  //max turn speed (rad/s), calculated, dont edit
  public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC =
      MAX_SPEED_METERS_PER_SEC / FL_POSITION.getNorm();

  // PID for tuning:
  //drive = velocity control (wheel rotations/sec)
  public static final double DRIVE_KP = 0.1;
  public static final double DRIVE_KS = 0.0;
  public static final double DRIVE_KV = 0.12;
  //steer = position control (module rotations)
  public static final double STEER_KP = 100.0;
  public static final double STEER_KD = 0.5;

  // SAFETY LIMITS:
  public static final double DRIVE_CURRENT_LIMIT_AMPS = 80.0;
  public static final double STEER_CURRENT_LIMIT_AMPS = 40.0;

  // DRIVING:
  //stick deadband (ignores tiny stick movements)
  public static final double STICK_DEADBAND = 0.1;
}