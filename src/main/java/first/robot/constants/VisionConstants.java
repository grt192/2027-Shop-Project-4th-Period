package first.robot.constants;

import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public final class VisionConstants {
  private VisionConstants() {}

  // CAMERAS:
  //names must match the PhotonVision web page
  public static final String FRONT_LEFT_CAMERA_NAME = "front_left";
  public static final String FRONT_RIGHT_CAMERA_NAME = "front_right";
  public static final String BACK_CAMERA_NAME = "back";

  // CAMERA MOUNTS:
  //from robot center on the floor (meters): x = forward, y = left, z = up
  //Rotation3d(roll, pitch, yaw) in radians: negative pitch = tilted up, yaw = way it faces
  public static final Transform3d ROBOT_TO_FRONT_LEFT_CAMERA =
      new Transform3d(0.25, 0.20, 0.20, new Rotation3d(0.0, Math.toRadians(-20), 0.0));
  public static final Transform3d ROBOT_TO_FRONT_RIGHT_CAMERA =
      new Transform3d(0.25, -0.20, 0.20, new Rotation3d(0.0, Math.toRadians(-20), 0.0));
  public static final Transform3d ROBOT_TO_BACK_CAMERA =
      new Transform3d(-0.25, 0.0, 0.20, new Rotation3d(0.0, Math.toRadians(-20), Math.PI));

  // FILTERING:
  //ignores 1-tag readings that are too unsure (0 = sure, 1 = unsure)
  public static final double MAX_AMBIGUITY = 0.3;
  //ignores readings that say the robot is floating or underground (meters)
  public static final double MAX_Z_ERROR = 0.75;

  //how much to trust vision for 1 tag at 1 meter (smaller = trust more)
  public static final double LINEAR_STD_DEV_BASELINE = 0.02; //meters
  public static final double ANGULAR_STD_DEV_BASELINE = 0.06; //radians

  //trust for each camera (raise one if its less accurate)
  public static final double[] CAMERA_STD_DEV_FACTORS = {1.0, 1.0, 1.0};

  // FOR SIMULATION ONLY:
  //OV9281 resolution
  public static final int SIM_RES_WIDTH = 1280;
  public static final int SIM_RES_HEIGHT = 800;
  //lens diagonal field of view (degrees)
  public static final double SIM_DIAGONAL_FOV_DEG = 90.0;
  public static final double SIM_FPS = 30.0;
  public static final double SIM_AVG_LATENCY_MS = 30.0;
}