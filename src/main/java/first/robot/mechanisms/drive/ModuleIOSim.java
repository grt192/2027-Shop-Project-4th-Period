package first.robot.mechanisms.drive;

import org.wpilib.math.geometry.Rotation2d;

public class ModuleIOSim implements ModuleIO {
  private static final double LOOP_PERIOD_SECS = 0.02;

  private double drivePositionRad = 0.0;
  private double driveVelocityRadPerSec = 0.0;
  private Rotation2d steerAngle = Rotation2d.ZERO;

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    //perfect wheels: adds up how far the wheel rolled this loop
    drivePositionRad += driveVelocityRadPerSec * LOOP_PERIOD_SECS;

    inputs.driveConnected = true;
    inputs.steerConnected = true;
    inputs.encoderConnected = true;
    inputs.drivePositionRad = drivePositionRad;
    inputs.driveVelocityRadPerSec = driveVelocityRadPerSec;
    inputs.steerPosition = steerAngle;
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveVelocityRadPerSec = velocityRadPerSec;
  }

  @Override
  public void setSteerPosition(Rotation2d angle) {
    steerAngle = angle;
  }

  @Override
  public void stop() {
    driveVelocityRadPerSec = 0.0;
  }
}