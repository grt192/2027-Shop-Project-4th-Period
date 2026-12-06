package first.robot.mechanisms.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

public interface ModuleIO {

  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public double drivePositionRad = 0.0; //how far the wheel has rolled (radians)
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean steerConnected = false;
    public boolean encoderConnected = false;
    public Rotation2d steerPosition = Rotation2d.ZERO; //which way the wheel points
    public double steerAppliedVolts = 0.0;
    public double steerCurrentAmps = 0.0;
  }

  public default void updateInputs(ModuleIOInputs inputs) {}

  //spins wheel at this speed (rad/s)
  public default void setDriveVelocity(double velocityRadPerSec) {}

  //points wheel this way
  public default void setSteerPosition(Rotation2d angle) {}

  //stops both motors
  public default void stop() {}
}