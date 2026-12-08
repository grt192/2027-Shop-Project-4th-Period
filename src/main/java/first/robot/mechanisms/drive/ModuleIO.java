package first.robot.mechanisms.drive;

import org.littletonrobotics.junction.AutoLog;

import first.utils.ComponentStatus.BrakeMode;
import first.utils.ComponentStatus.EncoderHealth;

public interface ModuleIO {

    @AutoLog
    public static class ModuleIOInputs {
        public double drivePositionRot = 0.0;
        public double driveVelocityRPS = 0.0;
        public double driveAppliedVoltage = 0.0;
        public double driveSupplyCurrentAmps = 0.0;
        public double driveStatorCurrentAmps = 0.0;
        public double driveTempC = 0.0;
        public boolean driveTempFault = false;
        public boolean driveConnected = false;

        public double steerPositionRot = 0.0;
        public double steerVelocityRPS = 0.0;
        public double steerAppliedVoltage = 0.0;
        public double steerSupplyCurrentAmps = 0.0;
        public double steerStatorCurrentAmps = 0.0;
        public double steerTempC = 0.0;
        public boolean steerTempFault = false;
        public boolean steerConnected = false;

        public double encoderAbsolutePositionRot = 0.0;
        public EncoderHealth encoderHealth = EncoderHealth.Unknown;
        public boolean encoderConnected = false;
    }

    default void updateInputs(ModuleIOInputs inputs) {
    }

    default void updateDrivePID(double kP, double kI, double kD) {
    }

    default void updateSteerPID(double kP, double kI, double kD) {
    }

    default void setDriveBrakeMode(BrakeMode mode) {
    }

    default void setDriveVoltageOut(double voltsOut) {
    }

    default void setSteerVoltageOut(double voltsOut) {
    }

    default void setDriveVelocityOut(double velocityOutRPS, double feedforwardVolts) {
    }

    default void setSteerPositionOut(double positionOutRot) {
    }

    default void stopDrive() {
    }

    default void stopSteer() {
    }
}
