package first.robot.mechanisms.drive;

import static first.robot.constants.SwerveConstants.*;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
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
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.MathUtil;

public class SwerveSubsystem implements Mechanism {
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; //FL, FR, BL, BR

  //kinematics = math that turns robot speed into 4 wheel speeds/angles
  private final SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(FL_POSITION, FR_POSITION, BL_POSITION, BR_POSITION);

  //last gyro angle (or from the wheels if no gyro)
  private Rotation2d rawGyroRotation = Rotation2d.ZERO;
  private SwerveModulePosition[] lastModulePositions = {
    new SwerveModulePosition(), new SwerveModulePosition(),
    new SwerveModulePosition(), new SwerveModulePosition()
  };

  //pose estimator = odometry that also takes vision readings
  private final SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, Pose2d.ZERO);

  public SwerveSubsystem(
      GyroIO gyroIO, ModuleIO flIO, ModuleIO frIO, ModuleIO blIO, ModuleIO brIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flIO, "FL");
    modules[1] = new Module(frIO, "FR");
    modules[2] = new Module(blIO, "BL");
    modules[3] = new Module(brIO, "BR");

    //runs periodic() every loop
    Scheduler.getDefault().addPeriodic(this::periodic);

    //stands still when nothing else is driving
    setDefaultCommand(stop());
  }

  //every 20ms: reads sensors, updates odometry, logs
  private void periodic() {
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Swerve/Gyro", gyroInputs);
    for (Module module : modules) {
      module.periodic();
    }

    //stops wheels when disabled
    if (RobotState.isDisabled()) {
      for (Module module : modules) {
        module.stop();
      }
    }

    //how far each wheel moved since last loop
    SwerveModulePosition[] modulePositions = getModulePositions();
    SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      moduleDeltas[i] =
          new SwerveModulePosition(
              modulePositions[i].distance - lastModulePositions[i].distance,
              modulePositions[i].angle);
      lastModulePositions[i] = modulePositions[i];
    }

    //uses gyro if it works, otherwise gets the turn from the wheels (sim too)
    if (gyroInputs.connected) {
      rawGyroRotation = gyroInputs.yawPosition;
    } else {
      Twist2d twist = kinematics.toTwist2d(moduleDeltas);
      rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
    }

    poseEstimator.update(rawGyroRotation, modulePositions);

    Logger.recordOutput("Swerve/Pose", getPose());
    Logger.recordOutput("Swerve/ModuleStates", getModuleVelocities());
  }

  // DRIVING:

  //drives at a robot-relative speed (forward m/s, left m/s, turn rad/s)
  public void runVelocity(ChassisVelocities velocities) {
    //small fix so it doesnt drift sideways while spinning
    ChassisVelocities discrete = velocities.discretize(0.02);
    SwerveModuleVelocity[] targets = kinematics.toSwerveModuleVelocities(discrete);
    //if one wheel is too fast, slows all of them evenly
    targets = SwerveDriveKinematics.desaturateWheelVelocities(targets, MAX_SPEED_METERS_PER_SEC);

    Logger.recordOutput("Swerve/ModuleSetpoints", targets);
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(targets[i]);
    }
  }

  //field-relative joystick driving (up = away from your driver station)
  public Command joystickDrive(
      DoubleSupplier xSupplier, DoubleSupplier ySupplier, DoubleSupplier omegaSupplier) {
    return runRepeatedly(() -> {
          //deadband, then squares input for finer control at low speeds
          double x = MathUtil.applyDeadband(xSupplier.getAsDouble(), STICK_DEADBAND);
          double y = MathUtil.applyDeadband(ySupplier.getAsDouble(), STICK_DEADBAND);
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), STICK_DEADBAND);
          x = Math.copySign(x * x, x);
          y = Math.copySign(y * y, y);
          omega = Math.copySign(omega * omega, omega);

          ChassisVelocities fieldVelocities =
              new ChassisVelocities(
                  x * MAX_SPEED_METERS_PER_SEC,
                  y * MAX_SPEED_METERS_PER_SEC,
                  omega * MAX_ANGULAR_SPEED_RAD_PER_SEC);

          //red alliance: flips 180 since away from you is the other way
          Rotation2d robotAngle = getRotation();
          if (isRedAlliance()) {
            robotAngle = robotAngle.plus(Rotation2d.PI);
          }
          runVelocity(fieldVelocities.toRobotRelative(robotAngle));
        })
        .named("Swerve.JoystickDrive");
  }

  //default command: wheels stopped
  public Command stop() {
    return runRepeatedly(() -> runVelocity(new ChassisVelocities())).named("Swerve.Stop");
  }

  //way the robot faces now = forward
  public Command resetHeading() {
    return Command.noRequirements(coroutine -> {
          Rotation2d forward = isRedAlliance() ? Rotation2d.PI : Rotation2d.ZERO;
          setPose(new Pose2d(getPose().getTranslation(), forward));
        })
        .named("Swerve.ResetHeading");
  }

  // ODOMETRY:

  //where the robot is on the field
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  //tells odometry where the robot is (start of auto, resets)
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
  }

  //vision sends where the cameras think the robot is
  public void addVisionMeasurement(
      Pose2d visionPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    poseEstimator.addVisionMeasurement(visionPose, timestampSeconds, stdDevs);
  }

  //current robot-relative speed
  public ChassisVelocities getChassisVelocities() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] positions = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      positions[i] = modules[i].getPosition();
    }
    return positions;
  }

  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] velocities = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      velocities[i] = modules[i].getVelocity();
    }
    return velocities;
  }

  private boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }
}