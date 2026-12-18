package first.robot.constants;

import first.utils.PIDConstants;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Translation2d;

public final class DriveConstants {
    private DriveConstants() {}

    public static final double STATUS_FREQUENCY_HZ = 50.0;
    public static final double LOOP_PERIOD_SECS = 0.02;

    public static final double TRACK_WIDTH_X_METERS = 0.64643; // SP4 wiki: axles 12.725 in from center (25.45 in apart)
    public static final double TRACK_WIDTH_Y_METERS = 0.64643; // SP4 wiki: axles 12.725 in from center (25.45 in apart)
    public static final double DRIVE_BASE_RADIUS_METERS = Math.hypot(TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0);
    public static final double WHEEL_RADIUS_METERS = 0.0508; // SP4 wiki: 2.000 in
    public static final double WHEEL_CIRCUMFERENCE_METERS = 2.0 * Math.PI * WHEEL_RADIUS_METERS;

    public static final double MAX_LINEAR_SPEED_MPS = 3.179; // SP4 wiki: true max drive speed
    public static final double MAX_ANGULAR_SPEED_RAD_PER_SEC = MAX_LINEAR_SPEED_MPS / DRIVE_BASE_RADIUS_METERS;

    public static final double JOYSTICK_DEADBAND = 0.1;
    public static final double X_LOCK_DELAY_SECS = 3.0;

    public static final Translation2d[] MODULE_TRANSLATIONS = {
            new Translation2d(TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0),
            new Translation2d(TRACK_WIDTH_X_METERS / 2.0, -TRACK_WIDTH_Y_METERS / 2.0),
            new Translation2d(-TRACK_WIDTH_X_METERS / 2.0, TRACK_WIDTH_Y_METERS / 2.0),
            new Translation2d(-TRACK_WIDTH_X_METERS / 2.0, -TRACK_WIDTH_Y_METERS / 2.0)
    };

    public static final class Drive {
        public static final double GEAR_REDUCTION = 8.25;

        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 70.0;
        public static final double STATOR_CURRENT_LIMIT_AMPS = 200.0;
        public static final double PEAK_TORQUE_CURRENT_AMPS = 120.0;

        /** torque current gains: amps per wheel rps */
        public static final PIDConstants DEFAULT_PID = PIDConstants.ZERO.withKP(9.5).withKD(0.1).withKS(0.5).withKV(0.99);
    }

    public static final class Steer {
        public static final double GEAR_REDUCTION = 160.0 / 7.0;

        public static final double SUPPLY_CURRENT_LIMIT_AMPS = 30.0;
        public static final double STATOR_CURRENT_LIMIT_AMPS = 50.0;
        public static final double PEAK_TORQUE_CURRENT_AMPS = 40.0;

        public static final PIDConstants DEFAULT_PID = PIDConstants.ZERO.withKP(190.0).withKD(7.0).withKS(1.0);
    }

    public static final class Gyro {
        public static final int PIGEON_ID = 24;
        public static final CANPort CAN_PORT = RobotConstants.GYRO_CAN_PORT; // change in RobotConstants
    }

    public record ModuleConfig(
        String name,
        CANPort canPort,
        int driveMotorId,
        int steerMotorId,
        int encoderId,
        boolean steerInverted,
        boolean encoderInverted) {}

    // swerve CAN port is set in RobotConstants
    public static final ModuleConfig[] MODULE_CONFIGS = {
            new ModuleConfig("FL", RobotConstants.SWERVE_CAN_PORT, 0, 1, 8, true, false),
            new ModuleConfig("FR", RobotConstants.SWERVE_CAN_PORT, 2, 3, 9, true, false),
            new ModuleConfig("BL", RobotConstants.SWERVE_CAN_PORT, 4, 5, 10, true, false),
            new ModuleConfig("BR", RobotConstants.SWERVE_CAN_PORT, 6, 7, 11, true, false),
    };
}
