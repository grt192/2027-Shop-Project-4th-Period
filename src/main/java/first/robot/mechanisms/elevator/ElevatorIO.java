package first.robot.mechanisms.elevator;

import org.littletonrobotics.junction.AutoLog;

// advantagekit IO layer: the "hardware interface" for the elevator
// ElevatorIOTalonFX = real motors, ElevatorIOSim = simulation, empty = log replay
// motor stuff here is all in MOTOR ROTATIONS, only ElevatorSubsystem deals in height
public interface ElevatorIO {

    // everything we read from the hardware each loop (advantagekit logs all of it automatically)
    @AutoLog
    public static class ElevatorIOInputs {
        public boolean leaderConnected = false;
        public boolean followerConnected = false;
        public boolean canrangeConnected = false;

        public double positionRotations = 0.0; // motor encoder, motor rotations
        public double velocityRotationsPerSec = 0.0;
        public double appliedVolts = 0.0;
        public double leaderCurrentAmps = 0.0;
        public double followerCurrentAmps = 0.0;

        public double canrangeDistanceMeters = 0.0; // raw distance the CANrange sees
        public boolean canrangeValid = false; // true if the CANrange reading can be trusted
    }

    // reads the sensors and fills in inputs
    public default void updateInputs(ElevatorIOInputs inputs) {}

    // tells the motors to go to (and hold) a position in motor rotations
    public default void setTargetRotations(double rotations) {}

    // runs the motors at a set voltage, no PID (manual control, soft limits still apply)
    public default void setVoltage(double volts) {}

    // stops powering the motors (brake mode still holds a little)
    public default void stop() {}

    // tells the encoder "you are at this many rotations right now" (used to zero with the CANrange)
    public default void resetRotations(double rotations) {}
}
