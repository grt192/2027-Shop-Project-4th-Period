package first.robot.mechanisms.drive;

import first.robot.constants.DriveConstants;
import first.utils.ComponentStatus.BrakeMode;
import first.utils.LoggedTunableNumber;
import first.utils.PIDConstants;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.controller.SimpleMotorFeedforward;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class Module {
    private static final PIDConstants DRIVE_PID = DriveConstants.Drive.DEFAULT_PID;
    private static final PIDConstants STEER_PID = DriveConstants.Steer.DEFAULT_PID;

    private static final LoggedTunableNumber driveKP = new LoggedTunableNumber("Drive/Module/DriveKP", DRIVE_PID.kP());
    private static final LoggedTunableNumber driveKD = new LoggedTunableNumber("Drive/Module/DriveKD", DRIVE_PID.kD());
    private static final LoggedTunableNumber driveKS = new LoggedTunableNumber("Drive/Module/DriveKS", DRIVE_PID.kS());
    private static final LoggedTunableNumber driveKV = new LoggedTunableNumber("Drive/Module/DriveKV", DRIVE_PID.kV());
    private static final LoggedTunableNumber steerKP = new LoggedTunableNumber("Drive/Module/SteerKP", STEER_PID.kP());
    private static final LoggedTunableNumber steerKD = new LoggedTunableNumber("Drive/Module/SteerKD", STEER_PID.kD());

    private final ModuleIO io;
    private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
    private final String name;

    private final LoggedTunableNumber.Watcher drivePIDWatcher = LoggedTunableNumber.watch(driveKP, driveKD);
    private final LoggedTunableNumber.Watcher driveFFWatcher = LoggedTunableNumber.watch(driveKS, driveKV);
    private final LoggedTunableNumber.Watcher steerPIDWatcher = LoggedTunableNumber.watch(steerKP, steerKD);

    private SimpleMotorFeedforward driveFeedforward = new SimpleMotorFeedforward(driveKS.get(), driveKV.get());

    public Module(ModuleIO io, String name) {
        this.io = io;
        this.name = name;
    }

    public void updateInputs() {
        io.updateInputs(inputs);
        Logger.processInputs("Drive/Module" + name, inputs);
    }

    public void periodic() {
        drivePIDWatcher.ifChanged(values -> io.updateDrivePID(values[0], 0.0, values[1]));
        driveFFWatcher.ifChanged(values -> driveFeedforward = new SimpleMotorFeedforward(values[0], values[1]));
        steerPIDWatcher.ifChanged(values -> io.updateSteerPID(values[0], 0.0, values[1]));
    }

    public SwerveModuleVelocity runSetpoint(SwerveModuleVelocity setpoint) {
        SwerveModuleVelocity optimized = setpoint.optimize(getAngle()).cosineScale(getAngle());

        double wheelRPS = optimized.velocity / DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
        io.setDriveVelocityOut(wheelRPS, driveFeedforward.calculate(wheelRPS));
        io.setSteerPositionOut(optimized.angle.getRotations());

        return optimized;
    }

    public void stop() {
        io.stopDrive();
        io.stopSteer();
    }

    public void setBrakeMode(BrakeMode mode) {
        io.setDriveBrakeMode(mode);
    }

    public Rotation2d getAngle() {
        return Rotation2d.fromRotations(inputs.steerPositionRot);
    }

    public double getPositionMeters() {
        return inputs.drivePositionRot * DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
    }

    public double getVelocityMetersPerSec() {
        return inputs.driveVelocityRPS * DriveConstants.WHEEL_CIRCUMFERENCE_METERS;
    }

    public SwerveModulePosition getPosition() {
        return new SwerveModulePosition(getPositionMeters(), getAngle());
    }

    public SwerveModuleVelocity getVelocity() {
        return new SwerveModuleVelocity(getVelocityMetersPerSec(), getAngle());
    }

    public boolean isConnected() {
        return inputs.driveConnected && inputs.steerConnected && inputs.encoderConnected;
    }
}
