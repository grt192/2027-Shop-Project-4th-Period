package first.robot.mechanisms.drive;

import first.robot.constants.DriveConstants;
import first.utils.ComponentStatus.EncoderHealth;

// simulated swerve module: "perfect wheels", no motor physics
// whatever speed/angle the code asks for, the fake wheel does right away
// (enough to see the robot drive on the field in advantagescope and test autos)
// all in wheel rotations + module rotations, same as ModuleIOTalonFX
public class ModuleIOSim implements ModuleIO {
    private static final double LOOP_PERIOD_SECS = DriveConstants.LOOP_PERIOD_SECS;

    // fastest the wheel can spin (rotations/sec), used for voltage control
    private static final double MAX_WHEEL_RPS =
        DriveConstants.MAX_LINEAR_SPEED_MPS / DriveConstants.WHEEL_CIRCUMFERENCE_METERS;

    private double drivePositionRot = 0.0; // how far the wheel has rolled (wheel rotations)
    private double driveVelocityRPS = 0.0; // how fast the wheel is spinning
    private double steerPositionRot = 0.0; // which way the wheel points (module rotations)

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        // add up how far the wheel rolled this loop
        drivePositionRot += driveVelocityRPS * LOOP_PERIOD_SECS;

        inputs.drivePositionRot = drivePositionRot;
        inputs.driveVelocityRPS = driveVelocityRPS;
        inputs.driveAppliedVoltage = driveVelocityRPS / MAX_WHEEL_RPS * 12.0;
        inputs.driveConnected = true;

        inputs.steerPositionRot = steerPositionRot;
        inputs.steerVelocityRPS = 0.0;
        inputs.steerConnected = true;

        // fake CANcoder reads the same angle (0 to 1 rotation)
        inputs.encoderAbsolutePositionRot = steerPositionRot - Math.floor(steerPositionRot);
        inputs.encoderHealth = EncoderHealth.Good;
        inputs.encoderConnected = true;
    }

    // velocity control: wheel spins at exactly the asked speed
    @Override
    public void setDriveVelocityOut(double velocityOutRPS, double feedforwardVolts) {
        driveVelocityRPS = velocityOutRPS;
    }

    // position control: wheel points exactly where asked
    @Override
    public void setSteerPositionOut(double positionOutRot) {
        steerPositionRot = positionOutRot;
    }

    // voltage control (not used for normal driving): 12V = max speed
    @Override
    public void setDriveVoltageOut(double voltsOut) {
        driveVelocityRPS = voltsOut / 12.0 * MAX_WHEEL_RPS;
    }

    @Override
    public void stopDrive() {
        driveVelocityRPS = 0.0;
    }

    @Override
    public void stopSteer() {
        // wheel just stays pointed where it is
    }
}
