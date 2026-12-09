package first.robot.constants;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public final class AutoConstants {
    private AutoConstants() {}

    // FIELD SPOTS:
    // where the robot goes (meters from the field corner, robot facing angle)
    // guessed from the apriltag positions, measure on the real shop field
    // (0,0) = field corner by tags 1-2, x along the long side, y along the short side
    // ALL of these are BLUE side spots, Drive flips them to the other side when we're red

    // where the robot starts auto (home square)
    public static final Pose2d START_POSE = new Pose2d(1.5, 2.3, Rotation2d.fromDegrees(0));
    // in front of the human intake station (tags 1-2), facing it
    public static final Pose2d HUMAN_STATION_POSE =
        new Pose2d(1.1, 1.0, Rotation2d.fromDegrees(-120));
    // in front of the low shelf (tags 3-4), facing it
    public static final Pose2d LOW_SHELF_POSE = new Pose2d(0.72, 3.8, Rotation2d.fromDegrees(90));
    // in front of the high shelf (tags 5-6), facing it
    public static final Pose2d HIGH_SHELF_POSE = new Pose2d(2.74, 3.4, Rotation2d.fromDegrees(90));

    // PATH SPEED LIMITS:
    public static final double MAX_VELOCITY_MPS = 2.0;
    public static final double MAX_ACCEL_MPS_SQ = 2.0;
    public static final double MAX_ANGULAR_VELOCITY_RAD_PER_SEC = 2.0 * Math.PI;
    public static final double MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ = 4.0 * Math.PI;

    // PATH FOLLOWING PID:
    // how hard the robot corrects when its off the path
    public static final double TRANSLATION_KP = 5.0;
    public static final double ROTATION_KP = 5.0;

    // how close (meters) counts as already there (skips driving)
    public static final double AT_POSE_TOLERANCE_METERS = 0.05;

    // ROBOT INFO FOR PATHPLANNER (from the SP4 wiki, without battery):
    public static final double ROBOT_MASS_KG = 35.199; // 77.6 lb, add ~5.7 kg if counting the battery
    public static final double ROBOT_MOI = 4.657; // how hard the robot is to spin (kg*m^2)
    public static final double WHEEL_COF = 1.5; // wheel grip

    // AUTO TIMING:
    // how long the rollers run in auto (seconds)
    public static final double AUTO_INTAKE_SECONDS = 1.5;
    public static final double AUTO_OUTTAKE_SECONDS = 1.0;
}
