package first.robot.mechanisms.drive;

import static first.robot.constants.SwerveConstants.WHEEL_RADIUS_METERS;

import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final String name;

  public Module(ModuleIO io, String name) {
    this.io = io;
    this.name = name;
  }

  //reads sensors + logs (called every loop)
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Swerve/Module" + name, inputs);
  }

  //goes to a target speed + angle
  public void runSetpoint(SwerveModuleVelocity target) {
    //flips wheel 180 + spins backward if thats a shorter turn
    target = target.optimize(getAngle());
    //slows down while the wheel is still turning
    target = target.cosineScale(getAngle());

    io.setDriveVelocity(target.velocity / WHEEL_RADIUS_METERS);
    io.setSteerPosition(target.angle);
  }

  public void stop() {
    io.stop();
  }

  public Rotation2d getAngle() {
    return inputs.steerPosition;
  }

  //how far the wheel rolled (meters), for odometry
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(inputs.drivePositionRad * WHEEL_RADIUS_METERS, getAngle());
  }

  //wheel speed (m/s) + angle
  public SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(inputs.driveVelocityRadPerSec * WHEEL_RADIUS_METERS, getAngle());
  }
}