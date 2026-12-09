package first.robot.constants;

import first.robot.mechanisms.vision.CameraConfig;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

public final class VisionConstants {
    private VisionConstants() {}

    public static final Field FIELD_LAYOUT = FieldConstants.SHOP_FIELD;
    public static final double FIELD_X_M = FieldConstants.FIELD_LENGTH_METERS;
    public static final double FIELD_Y_M = FieldConstants.FIELD_WIDTH_METERS;

    public static final double ROBOT_RADIUS_M = 0.4191;
    public static final double XY_TOLERANCE_M = 0.5;
    public static final double Z_TOLERANCE_M = 0.25;

    public static final double MIN_X_M = ROBOT_RADIUS_M - XY_TOLERANCE_M;
    public static final double MAX_X_M = FIELD_X_M - (ROBOT_RADIUS_M - XY_TOLERANCE_M);
    public static final double MIN_Y_M = ROBOT_RADIUS_M - XY_TOLERANCE_M;
    public static final double MAX_Y_M = FIELD_Y_M - (ROBOT_RADIUS_M - XY_TOLERANCE_M);

    public static final double STD_DIST_PWR = 1.2;
    public static final double XY_COEFF_MULTI_TAG = 0.01;
    public static final double XY_COEFF_SINGLE_TAG = 0.01;
    public static final double THETA_COEFF = 0.03;

    public static final double TARGET_LOG_TIME_SECS = 0.1;

    // CAMERAS:
    // names must match the PhotonVision web page
    // mounts are from robot center on the floor (meters): x = forward, y = left, z = up
    // Rotation3d(roll, pitch, yaw) in radians: negative pitch = tilted up, yaw = way it faces
    public static final CameraConfig FRONT_LEFT_CAMERA =
        new CameraConfig(
            "front_left",
            new Transform3d(0.25, 0.20, 0.20, new Rotation3d(0.0, Math.toRadians(-20), 0.0)),
            1.0);
    public static final CameraConfig FRONT_RIGHT_CAMERA =
        new CameraConfig(
            "front_right",
            new Transform3d(0.25, -0.20, 0.20, new Rotation3d(0.0, Math.toRadians(-20), 0.0)),
            1.0);
    public static final CameraConfig BACK_CAMERA =
        new CameraConfig(
            "back",
            new Transform3d(-0.25, 0.0, 0.20, new Rotation3d(0.0, Math.toRadians(-20), Math.PI)),
            1.0);
}
