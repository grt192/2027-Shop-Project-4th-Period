package first.robot.mechanisms.elevator;

import org.littletonrobotics.junction.AutoLog;

//advantagekit IO layer: the "hardware interface" for the elevator
//ElevatorIOTalonFX = real motors, ElevatorIOSim = simulation, empty = log replay
public interface ElevatorIO {

  //everything we read from the hardware each loop (advantagekit logs all of it automatically)
  @AutoLog
  public static class ElevatorIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public boolean canrangeConnected = false;

    public double heightMeters = 0.0; //from the motor encoder
    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double leaderCurrentAmps = 0.0;
    public double followerCurrentAmps = 0.0;

    public double canrangeHeightMeters = 0.0; //height measured by the CANrange
    public boolean canrangeValid = false; //true if the CANrange reading can be trusted
  }

  //reads the sensors and fills in inputs
  public default void updateInputs(ElevatorIOInputs inputs) {}

  //tells the motors to go to (and hold) a height in meters
  public default void setTargetHeight(double heightMeters) {}

  //stops powering the motors (brake mode still holds a little)
  public default void stop() {}

  //tells the encoder "you are at this height right now" (used to zero with the CANrange)
  public default void resetHeight(double heightMeters) {}
}