package first.robot.mechanisms.drive;

import org.littletonrobotics.junction.AutoLog;

public interface GyroIO {

    @AutoLog
    public static class GyroIOInputs {
        public double yawPositionRot = 0.0;
        public double yawVelocityRPS = 0.0;
        public double pitchPositionRot = 0.0;
        public double rollPositionRot = 0.0;
        public double tempC = 0.0;
        public boolean connected = false;
    }

    default void updateInputs(GyroIOInputs inputs) {
    }

    default void setYaw(double yawRot) {
    }
}
