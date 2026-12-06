package first.robot.mechanisms.drive;

import org.littletonrobotics.junction.AutoLog;
import org.wpilib.math.geometry.Rotation2d;

public interface GyroIO {

  @AutoLog
  public static class GyroIOInputs {
    public boolean connected = false;
    public Rotation2d yawPosition = Rotation2d.ZERO; //which way the robot faces
    public double yawVelocityRadPerSec = 0.0; //how fast its turning
  }

  public default void updateInputs(GyroIOInputs inputs) {}
}