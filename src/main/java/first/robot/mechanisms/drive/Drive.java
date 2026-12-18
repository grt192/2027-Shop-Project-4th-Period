package first.robot.mechanisms.drive;

import static first.robot.constants.AutoConstants.*;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import com.pathplanner.lib.util.FlippingUtil;
import first.robot.constants.DriveConstants;
import first.robot.constants.FieldConstants;
import first.robot.mechanisms.vision.TimestampedVisionUpdate;
import first.utils.ComponentStatus.BrakeMode;
import java.util.List;
import java.util.function.Consumer;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;

public class Drive implements Mechanism {


    // PATHPLANNER SETUP:
    // robot info pathplanner uses so paths have realistic speeds
    private static final RobotConfig ROBOT_CONFIG =
        new RobotConfig(
            ROBOT_MASS_KG,
            ROBOT_MOI,
            new ModuleConfig(
                DriveConstants.WHEEL_RADIUS_METERS,
                DriveConstants.MAX_LINEAR_SPEED_MPS,
                WHEEL_COF,
                DCMotor.getKrakenX60Foc(1), // FOC bc the drive motors run with FOC on (ModuleIOTalonFX)
                DriveConstants.Drive.GEAR_REDUCTION,
                DriveConstants.Drive.STATOR_CURRENT_LIMIT_AMPS,
                1),
            DriveConstants.MODULE_TRANSLATIONS);

    // speed limits for paths made on the fly


    private static final PathConstraints PATH_CONSTRAINTS =
        new PathConstraints(
            MAX_VELOCITY_MPS,
            MAX_ACCEL_MPS_SQ,
            MAX_ANGULAR_VELOCITY_RAD_PER_SEC,
            MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ,
            12.0);

    // PID that pulls the robot back onto the path
    private static final PPHolonomicDriveController PATH_CONTROLLER =
        new PPHolonomicDriveController(
            new PIDConstants(TRANSLATION_KP, 0.0, 0.0), new PIDConstants(ROTATION_KP, 0.0, 0.0));

    // ALLIANCE FLIPPING:
    // every pose and path is written for BLUE, on red they get flipped to the other side
    // pathplanner thinks the field is full size, so tell it the shop field size
    // (red side = blue side rotated 180, which is pathplanner's default flip)
    static {
        FlippingUtil.fieldSizeX = FieldConstants.FIELD_LENGTH_METERS;
        FlippingUtil.fieldSizeY = FieldConstants.FIELD_WIDTH_METERS;
    }

    // true if the driver station says red (counts as blue until it knows)
    public static boolean isRedAlliance() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }

    // blue pose in, same pose on our side out (no change on blue)
    public static Pose2d flipForAlliance(Pose2d bluePose) {
        return isRedAlliance() ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
    }

    private final GyroIO gyroIO;
    private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
    private final Module[] modules = new Module[4];

    private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(DriveConstants.MODULE_TRANSLATIONS);
    private final SwerveDrivePoseEstimator poseEstimator;

    private SwerveModulePosition[] lastModulePositions = new SwerveModulePosition[4];
    private Rotation2d rawGyroRotation = Rotation2d.ZERO;
    private Consumer<Pose2d> poseResetListener = pose -> {
    };
    private Rotation2d driverHeadingOffset = Rotation2d.ZERO;
    private Rotation2d gyroForwardOffset = Rotation2d.ZERO; // for gyro-only driving (manual teleop)
    private Optional<Alliance> appliedAlliance = Optional.empty();

    public Drive(GyroIO gyroIO, ModuleIO flIO, ModuleIO frIO, ModuleIO blIO, ModuleIO brIO) {
        this.gyroIO = gyroIO;
        modules[0] = new Module(flIO, DriveConstants.MODULE_CONFIGS[0].name());
        modules[1] = new Module(frIO, DriveConstants.MODULE_CONFIGS[1].name());
        modules[2] = new Module(blIO, DriveConstants.MODULE_CONFIGS[2].name());
        modules[3] = new Module(brIO, DriveConstants.MODULE_CONFIGS[3].name());

        if (!ROBOT_CONFIG.hasValidConfig()) {
            DriverStationErrors.reportWarning(
                "PathPlanner app robot config doesnt match the code, check the alerts", false);

        }

        for (int i = 0; i < 4; i++) {
            lastModulePositions[i] = new SwerveModulePosition();
        }
        poseEstimator = new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    private void periodic() {
        gyroIO.updateInputs(gyroInputs);
        Logger.processInputs("Drive/Gyro", gyroInputs);
        for (Module module : modules) {
            module.updateInputs();
            module.periodic();
        }

        SwerveModulePosition[] modulePositions = getModulePositions();
        if (gyroInputs.connected) {
            rawGyroRotation = Rotation2d.fromRotations(gyroInputs.yawPositionRot);
        } else {
            Twist2d twist = kinematics.toTwist2d(lastModulePositions, modulePositions);
            rawGyroRotation = rawGyroRotation.plus(Rotation2d.fromRadians(twist.dtheta));
        }
        lastModulePositions = modulePositions;
        poseEstimator.update(rawGyroRotation, modulePositions);
        updateAlliance();

        Logger.recordOutput("Drive/Pose", getPose());
        Logger.recordOutput("Drive/Heading/RawGyro", rawGyroRotation);
        Logger.recordOutput("Drive/Heading/UsingWheelHeading", !gyroInputs.connected);
        Logger.recordOutput("Drive/Heading/Field", getRotation());
        Logger.recordOutput("Drive/Heading/DriverOffset", driverHeadingOffset);
        Logger.recordOutput("Drive/Heading/Driver", getDriverHeading());
        Logger.recordOutput("Drive/Heading/GyroOnly", getGyroHeading());
        Logger.recordOutput("Drive/MeasuredStates", getModuleVelocities());
        Logger.recordOutput("Drive/MeasuredChassisVelocities", getChassisVelocities());
    }

    public void runVelocity(ChassisVelocities velocities) {
        ChassisVelocities discretized = velocities.discretize(DriveConstants.LOOP_PERIOD_SECS);
        SwerveModuleVelocity[] setpoints = SwerveDriveKinematics.desaturateWheelVelocities(
            kinematics.toSwerveModuleVelocities(discretized),
            DriveConstants.MAX_LINEAR_SPEED_MPS);

        SwerveModuleVelocity[] optimized = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }

        Logger.recordOutput("Drive/SetpointStates", setpoints);
        Logger.recordOutput("Drive/OptimizedSetpointStates", optimized);
    }

    public void stop() {
        runVelocity(new ChassisVelocities());
    }

    public void stopWithX() {
        SwerveModuleVelocity[] setpoints = new SwerveModuleVelocity[4];
        SwerveModuleVelocity[] optimized = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            setpoints[i] = new SwerveModuleVelocity(0.0, DriveConstants.MODULE_TRANSLATIONS[i].getAngle().orElse(Rotation2d.ZERO));
            optimized[i] = modules[i].runSetpoint(setpoints[i]);
        }
        Logger.recordOutput("Drive/SetpointStates", setpoints);
        Logger.recordOutput("Drive/OptimizedSetpointStates", optimized);
    }

    public void setBrakeMode(BrakeMode mode) {
        for (Module module : modules) {
            module.setBrakeMode(mode);
        }
    }

    public Command joystickDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
        return joystickDrive(xSupplier, ySupplier, omegaSupplier, this::getDriverHeading, "Drive.JoystickDrive");
    }

    // field-relative driving that ONLY uses the gyro (no odometry, no vision, no apriltags)
    // forward = the way the robot faced when the code started or when resetGyroHeading was pressed
    public Command gyroJoystickDrive(DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
        return joystickDrive(xSupplier, ySupplier, omegaSupplier, this::getGyroHeading, "Drive.GyroJoystickDrive");
    }

    // same joystick driving, heading = which way the code thinks the robot faces
    private Command joystickDrive(
        DoubleSupplier xSupplier,
        DoubleSupplier ySupplier,
        DoubleSupplier omegaSupplier,
        Supplier<Rotation2d> heading,
        String name) {
        return run(coroutine -> {
            double lastInputTime = Timer.getTimestamp();
            while (true) {
                double x = MathUtil.applyDeadband(xSupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);
                double y = MathUtil.applyDeadband(ySupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);
                double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DriveConstants.JOYSTICK_DEADBAND);

                if (x != 0.0 || y != 0.0 || omega != 0.0) {
                    lastInputTime = Timer.getTimestamp();
                } else if (Timer.getTimestamp() - lastInputTime > DriveConstants.X_LOCK_DELAY_SECS) {
                    stopWithX();
                    coroutine.yield();
                    continue;
                }

                double magnitude = Math.min(Math.hypot(x, y), 1.0);
                double direction = Math.atan2(y, x);
                magnitude = magnitude * magnitude;
                omega = Math.copySign(omega * omega, omega);

                ChassisVelocities fieldRelative = new ChassisVelocities(
                    magnitude * Math.cos(direction) * DriveConstants.MAX_LINEAR_SPEED_MPS,
                    magnitude * Math.sin(direction) * DriveConstants.MAX_LINEAR_SPEED_MPS,
                    omega * DriveConstants.MAX_ANGULAR_SPEED_RAD_PER_SEC);
                runVelocity(fieldRelative.toRobotRelative(heading.get()));
                coroutine.yield();
            }
        })
            .whenCanceled(this::stop)
            .named(name);
    }

    // DO NOTHING: sends nothing at all to the swerve motors (for testing / phoenix tuner)
    // only lasts while the opmode that calls useIdle is running
    public void useIdle() {
        setDefaultCommand(run(coroutine -> coroutine.park()).named("Drive.DoNothing"));
    }

    public Command stopCommand() {
        return runRepeatedly(this::stop).named("Drive.Stop");
    }

    public Command xLockCommand() {
        return runRepeatedly(this::stopWithX).named("Drive.XLock");
    }

    public Command resetDriverHeadingCommand() {
        return run(coroutine -> resetDriverHeading()).named("Drive.ResetDriverHeading");
    }

    // PATH FOLLOWING (commands v3 + pathplanner's path math):
    // pathplanner's own AutoBuilder commands are commands v2, so we follow paths ourselves

    // follows a path, the supplier makes/loads the path right when the command starts
    public Command followPath(Supplier<PathPlannerPath> pathSupplier, String name) {
        return run(coroutine -> {
            PathPlannerPath path = pathSupplier.get();
            if (path == null) {
                return; // no path (already there, or it didnt load)
            }

            // pathplanner event markers are commands v2 (not in our project), so they crash the trajectory
            // drop them, the auto opmode runs the elevator/roller steps itself
            if (!path.getEventMarkers().isEmpty()) {
                path = withoutEventMarkers(path);
            }

            // red = flip the path to our side (checked now since the alliance is known by the time it runs)
            if (isRedAlliance() && !path.preventFlipping) {
                path = path.flipPath();
            }

            // turn the path into a timed plan, starting from how the robot is moving right now
            PathPlannerTrajectory trajectory =
                path.generateTrajectory(getChassisVelocities(), getRotation(), ROBOT_CONFIG);
            PATH_CONTROLLER.reset(getPose(), getChassisVelocities());

            // every loop: look up where we should be right now and drive toward it
            double startTime = Timer.getTimestamp();
            double elapsed = 0.0;
            while (elapsed < trajectory.getTotalTimeSeconds()) {
                elapsed = Timer.getTimestamp() - startTime;
                PathPlannerTrajectoryState target = trajectory.sample(elapsed);
                Logger.recordOutput("Auto/TargetPose", target.pose);
                runVelocity(PATH_CONTROLLER.calculateRobotRelativeSpeeds(getPose(), target));
                coroutine.yield(); // wait for the next loop
            }

            // path done
            stop();
        })
            // if the path gets cut off early (button let go, auto ends) stop the wheels too
            .whenCanceled(this::stop)
            .named(name);
    }

    // makes a straight path from where the robot is now to the target, then follows it
    // target is a BLUE side pose, it gets flipped here on red
    public Command driveToPose(Supplier<Pose2d> targetSupplier, String name) {
        return followPath(() -> {
            Pose2d start = getPose();
            Pose2d end = flipForAlliance(targetSupplier.get());

            // already close enough, skip driving
            if (start.getTranslation().getDistance(end.getTranslation()) < AT_POSE_TOLERANCE_METERS) {
                return null;
            }

            // direction the robot travels (not the way it faces)
            Rotation2d travel = new Rotation2d(end.getX() - start.getX(), end.getY() - start.getY());
            List<Waypoint> waypoints =
                PathPlannerPath.waypointsFromPoses(
                    new Pose2d(start.getTranslation(), travel),
                    new Pose2d(end.getTranslation(), travel));

            // start facing the way it faces now, end facing the target angle and stopped
            PathPlannerPath path =
                new PathPlannerPath(
                    waypoints,
                    PATH_CONSTRAINTS,
                    new IdealStartingState(0.0, start.getRotation()),
                    new GoalEndState(0.0, end.getRotation()));
            // already on the right side, so followPath shouldnt flip it again
            path.preventFlipping = true;
            return path;
        }, name);
    }

    // PATH FILES (paths drawn in the pathplanner app):
    // files live in src/main/deploy/pathplanner/paths/NAME.path

    // loads a path file by name (no .path at the end)
    // if it cant load, shows an error on the driver station and gives back null instead of crashing
    public static PathPlannerPath loadPath(String pathName) {
        try {
            return PathPlannerPath.fromPathFile(pathName);
        } catch (Exception e) {
            DriverStationErrors.reportError("Couldnt load path " + pathName + ": " + e.getMessage(), false);
            return null;
        }
    }

    // copy of a path with the same shape but no event markers
    private static PathPlannerPath withoutEventMarkers(PathPlannerPath path) {
        PathPlannerPath copy =
            new PathPlannerPath(
                path.getWaypoints(),
                path.getRotationTargets(),
                path.getPointTowardsZones(),
                path.getConstraintZones(),
                List.of(),
                path.getGlobalConstraints(),
                path.getIdealStartingState(),
                path.getGoalEndState(),
                path.isReversed());
        copy.preventFlipping = path.preventFlipping;
        return copy;
    }

    // follows a path that was already loaded (gets flipped on red like every other path)
    public Command followPath(PathPlannerPath path, String name) {
        return followPath(() -> path, name);
    }

    // tells odometry the robot is sitting at the start of this path (flipped on red)
    // only right if the robot is really placed there before auto
    public void resetToPathStart(PathPlannerPath path) {
        if (path == null) {
            return;
        }
        path.getStartingHolonomicPose().ifPresent(pose -> setPose(flipForAlliance(pose)));
    }

    public SwerveModulePosition[] getModulePositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[4];
        for (int i = 0; i < 4; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    public SwerveModuleVelocity[] getModuleVelocities() {
        SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
        for (int i = 0; i < 4; i++) {
            velocities[i] = modules[i].getVelocity();
        }
        return velocities;
    }

    public ChassisVelocities getChassisVelocities() {
        return kinematics.toChassisVelocities(getModuleVelocities());
    }

    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    public Rotation2d getRotation() {
        return getPose().getRotation();
    }

    private void updateAlliance() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        if (alliance.isEmpty() || alliance.equals(appliedAlliance) || !RobotState.isDisabled()) {
            return;
        }
        appliedAlliance = alliance;

        Rotation2d allianceForward = getAllianceForward(alliance.get());
        setPose(new Pose2d(getPose().getTranslation(), allianceForward));
        driverHeadingOffset = allianceForward;
        Logger.recordOutput("Drive/Heading/AppliedAlliance", alliance.get().toString());
    }

    public static Rotation2d getAllianceForward(Alliance alliance) {
        return alliance == Alliance.RED ? Rotation2d.PI : Rotation2d.ZERO;
    }

    // GYRO-ONLY HEADING (manual teleop):
    // raw gyro angle minus where "forward" was set, never touched by odometry or vision
    public Rotation2d getGyroHeading() {
        return rawGyroRotation.minus(gyroForwardOffset);
    }

    // way the robot faces right now = forward (for gyro-only driving)
    public Command resetGyroHeadingCommand() {
        return Command.noRequirements(coroutine -> gyroForwardOffset = rawGyroRotation)
            .named("Drive.ResetGyroHeading");
    }

    public Rotation2d getDriverHeading() {
        return getRotation().minus(driverHeadingOffset);
    }

    public void resetDriverHeading() {
        driverHeadingOffset = getRotation();
        Logger.recordOutput("Drive/Heading/DriverResetAt", getRotation());
    }

    public void setPose(Pose2d pose) {
        poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
        poseResetListener.accept(pose);
        Logger.recordOutput("Drive/Heading/PoseResetTo", pose);
    }

    public void setPoseResetListener(Consumer<Pose2d> listener) {
        poseResetListener = listener;
    }

    public void addVisionMeasurement(TimestampedVisionUpdate update) {
        poseEstimator.addVisionMeasurement(update.pose().toPose2d(), update.timestamp(), update.stdDevs());
    }

    public SwerveDriveKinematics getKinematics() {
        return kinematics;
    }
}
