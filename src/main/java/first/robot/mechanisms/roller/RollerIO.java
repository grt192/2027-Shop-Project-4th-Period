package first.robot.mechanisms.roller;

import org.littletonrobotics.junction.AutoLog;

// advantagekit IO layer: the "hardware interface" for the two rollers
// RollerIOTalonFX = real motors, RollerIOSim = simulation, empty = log replay
public interface RollerIO {

    // everything we read from the hardware each loop (advantagekit logs all of it automatically)
    @AutoLog
    public static class RollerIOInputs {
        public boolean topConnected = false;
        public boolean bottomConnected = false;

        public double topVelocityRotPerSec = 0.0;
        public double bottomVelocityRotPerSec = 0.0;
        public double topAppliedVolts = 0.0;
        public double bottomAppliedVolts = 0.0;
        public double topCurrentAmps = 0.0;
        public double bottomCurrentAmps = 0.0;
    }

    // reads the sensors and fills in inputs
    public default void updateInputs(RollerIOInputs inputs) {}

    // runs both rollers at the same voltage (positive = intake, negative = outtake)
    public default void setVoltage(double volts) {}

    // stops both rollersx
    public default void stop() {}
}
