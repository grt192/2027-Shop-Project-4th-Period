package first.robot.mechanisms.drive;

import static first.utils.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MagnetHealthValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import first.robot.constants.DriveConstants;
import first.robot.constants.DriveConstants.ModuleConfig;
import first.utils.ComponentStatus.BrakeMode;
import first.utils.PIDConstants;
import first.utils.PhoenixUtil;
import java.util.List;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

public class ModuleIOTalonFX implements ModuleIO {
    private final CANPort canPort;

    private final TalonFX driveMotor;
    private final TalonFX steerMotor;
    private final CANcoder encoder;

    private final TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    private final TalonFXConfiguration steerConfig = new TalonFXConfiguration();

    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(true);
    private final VelocityTorqueCurrentFOC velocityRequest = new VelocityTorqueCurrentFOC(0.0);
    private final PositionTorqueCurrentFOC positionRequest = new PositionTorqueCurrentFOC(0.0);

    private final StatusSignal<Angle> drivePosition;
    private final StatusSignal<AngularVelocity> driveVelocity;
    private final StatusSignal<Voltage> driveAppliedVolts;
    private final StatusSignal<Current> driveSupplyCurrent;
    private final StatusSignal<Current> driveStatorCurrent;
    private final StatusSignal<Temperature> driveTemp;
    private final StatusSignal<Boolean> driveTempFault;
    private final List<BaseStatusSignal> driveSignals;

    private final StatusSignal<Angle> steerPosition;
    private final StatusSignal<AngularVelocity> steerVelocity;
    private final StatusSignal<Voltage> steerAppliedVolts;
    private final StatusSignal<Current> steerSupplyCurrent;
    private final StatusSignal<Current> steerStatorCurrent;
    private final StatusSignal<Temperature> steerTemp;
    private final StatusSignal<Boolean> steerTempFault;
    private final List<BaseStatusSignal> steerSignals;

    private final StatusSignal<Angle> encoderAbsolutePosition;
    private final StatusSignal<MagnetHealthValue> encoderHealth;
    private final List<BaseStatusSignal> encoderSignals;

    public ModuleIOTalonFX(ModuleConfig config) {
        canPort = config.canPort();
        CANBus canBus = new CANBus(canPort);

        driveMotor = new TalonFX(config.driveMotorId(), canBus);
        steerMotor = new TalonFX(config.steerMotorId(), canBus);
        encoder = new CANcoder(config.encoderId(), canBus);

        PIDConstants drivePID = DriveConstants.Drive.DEFAULT_PID;
        driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        driveConfig.Feedback.SensorToMechanismRatio = DriveConstants.Drive.GEAR_REDUCTION;
        driveConfig.Slot0 = new Slot0Configs()
            .withKP(drivePID.kP())
            .withKI(drivePID.kI())
            .withKD(drivePID.kD());
        driveConfig.TorqueCurrent.PeakForwardTorqueCurrent = DriveConstants.Drive.PEAK_TORQUE_CURRENT_AMPS;
        driveConfig.TorqueCurrent.PeakReverseTorqueCurrent = -DriveConstants.Drive.PEAK_TORQUE_CURRENT_AMPS;
        driveConfig.CurrentLimits.SupplyCurrentLimit = DriveConstants.Drive.SUPPLY_CURRENT_LIMIT_AMPS;
        driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        driveConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.Drive.STATOR_CURRENT_LIMIT_AMPS;
        driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        tryUntilOk(5, () -> driveMotor.getConfigurator().apply(driveConfig, 0.25));
        tryUntilOk(5, () -> driveMotor.setPosition(0.0, 0.25));

        PIDConstants steerPID = DriveConstants.Steer.DEFAULT_PID;
        steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        steerConfig.MotorOutput.Inverted = config.steerInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
        steerConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
        steerConfig.Feedback.FeedbackRemoteSensorID = config.encoderId();
        steerConfig.Feedback.RotorToSensorRatio = DriveConstants.Steer.GEAR_REDUCTION;
        steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
        steerConfig.Slot0 = new Slot0Configs()
            .withKP(steerPID.kP())
            .withKI(steerPID.kI())
            .withKD(steerPID.kD())
            .withKS(steerPID.kS())
            .withKV(steerPID.kV());
        steerConfig.TorqueCurrent.PeakForwardTorqueCurrent = DriveConstants.Steer.PEAK_TORQUE_CURRENT_AMPS;
        steerConfig.TorqueCurrent.PeakReverseTorqueCurrent = -DriveConstants.Steer.PEAK_TORQUE_CURRENT_AMPS;
        steerConfig.CurrentLimits.SupplyCurrentLimit = DriveConstants.Steer.SUPPLY_CURRENT_LIMIT_AMPS;
        steerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        steerConfig.CurrentLimits.StatorCurrentLimit = DriveConstants.Steer.STATOR_CURRENT_LIMIT_AMPS;
        steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        tryUntilOk(5, () -> steerMotor.getConfigurator().apply(steerConfig, 0.25));

        CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
        StatusCode encoderRefresh = tryUntilOk(5, () -> encoder.getConfigurator().refresh(encoderConfig, 0.25));
        if (encoderRefresh.isOK()) {
            encoderConfig.MagnetSensor.SensorDirection = config.encoderInverted()
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
            tryUntilOk(5, () -> encoder.getConfigurator().apply(encoderConfig, 0.25));
        }

        drivePosition = driveMotor.getPosition(false);
        driveVelocity = driveMotor.getVelocity(false);
        driveAppliedVolts = driveMotor.getMotorVoltage(false);
        driveSupplyCurrent = driveMotor.getSupplyCurrent(false);
        driveStatorCurrent = driveMotor.getStatorCurrent(false);
        driveTemp = driveMotor.getDeviceTemp(false);
        driveTempFault = driveMotor.getFault_DeviceTemp(false);
        driveSignals = List.of(
            drivePosition,
            driveVelocity,
            driveAppliedVolts,
            driveSupplyCurrent,
            driveStatorCurrent,
            driveTemp,
            driveTempFault);

        steerPosition = steerMotor.getPosition(false);
        steerVelocity = steerMotor.getVelocity(false);
        steerAppliedVolts = steerMotor.getMotorVoltage(false);
        steerSupplyCurrent = steerMotor.getSupplyCurrent(false);
        steerStatorCurrent = steerMotor.getStatorCurrent(false);
        steerTemp = steerMotor.getDeviceTemp(false);
        steerTempFault = steerMotor.getFault_DeviceTemp(false);
        steerSignals = List.of(
            steerPosition,
            steerVelocity,
            steerAppliedVolts,
            steerSupplyCurrent,
            steerStatorCurrent,
            steerTemp,
            steerTempFault);

        encoderAbsolutePosition = encoder.getAbsolutePosition(false);
        encoderHealth = encoder.getMagnetHealth(false);
        encoderSignals = List.of(encoderAbsolutePosition, encoderHealth);

        tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.STATUS_FREQUENCY_HZ, driveSignals));
        tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.STATUS_FREQUENCY_HZ, steerSignals));
        tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.STATUS_FREQUENCY_HZ, encoderSignals));
        tryUntilOk(5, () -> ParentDevice.optimizeBusUtilizationForAll(driveMotor, steerMotor, encoder));

        PhoenixUtil.registerSignals(canPort, driveSignals);
        PhoenixUtil.registerSignals(canPort, steerSignals);
        PhoenixUtil.registerSignals(canPort, encoderSignals);
    }

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
        inputs.drivePositionRot = drivePosition.getValueAsDouble();
        inputs.driveVelocityRPS = driveVelocity.getValueAsDouble();
        inputs.driveAppliedVoltage = driveAppliedVolts.getValueAsDouble();
        inputs.driveSupplyCurrentAmps = driveSupplyCurrent.getValueAsDouble();
        inputs.driveStatorCurrentAmps = driveStatorCurrent.getValueAsDouble();
        inputs.driveTempC = driveTemp.getValueAsDouble();
        inputs.driveTempFault = driveTempFault.getValue();
        inputs.driveConnected = BaseStatusSignal.isAllGood(driveSignals);

        inputs.steerPositionRot = steerPosition.getValueAsDouble();
        inputs.steerVelocityRPS = steerVelocity.getValueAsDouble();
        inputs.steerAppliedVoltage = steerAppliedVolts.getValueAsDouble();
        inputs.steerSupplyCurrentAmps = steerSupplyCurrent.getValueAsDouble();
        inputs.steerStatorCurrentAmps = steerStatorCurrent.getValueAsDouble();
        inputs.steerTempC = steerTemp.getValueAsDouble();
        inputs.steerTempFault = steerTempFault.getValue();
        inputs.steerConnected = BaseStatusSignal.isAllGood(steerSignals);

        inputs.encoderAbsolutePositionRot = encoderAbsolutePosition.getValueAsDouble();
        inputs.encoderHealth = PhoenixUtil.toEncoderHealth(encoderHealth.getValue());
        inputs.encoderConnected = BaseStatusSignal.isAllGood(encoderSignals);
    }

    @Override
    public void updateDrivePID(double kP, double kI, double kD) {
        driveConfig.Slot0.withKP(kP).withKI(kI).withKD(kD);
        tryUntilOk(5, () -> driveMotor.getConfigurator().apply(driveConfig.Slot0, 0.25));
    }

    @Override
    public void updateSteerPID(double kP, double kI, double kD) {
        steerConfig.Slot0.withKP(kP).withKI(kI).withKD(kD);
        tryUntilOk(5, () -> steerMotor.getConfigurator().apply(steerConfig.Slot0, 0.25));
    }

    @Override
    public void setDriveBrakeMode(BrakeMode mode) {
        if (mode == BrakeMode.Unknown) {
            return;
        }
        driveConfig.MotorOutput.NeutralMode = mode == BrakeMode.Brake
            ? NeutralModeValue.Brake
            : NeutralModeValue.Coast;
        tryUntilOk(5, () -> driveMotor.getConfigurator().apply(driveConfig.MotorOutput, 0.25));
    }

    @Override
    public void setDriveVoltageOut(double voltsOut) {
        driveMotor.setControl(voltageRequest.withOutput(voltsOut));
    }

    @Override
    public void setSteerVoltageOut(double voltsOut) {
        steerMotor.setControl(voltageRequest.withOutput(voltsOut));
    }

    @Override
    public void setDriveVelocityOut(double velocityOutRPS, double feedforwardVolts) {
        driveMotor.setControl(velocityRequest.withVelocity(velocityOutRPS).withFeedForward(feedforwardVolts));
    }

    @Override
    public void setSteerPositionOut(double positionOutRot) {
        steerMotor.setControl(positionRequest.withPosition(positionOutRot));
    }

    @Override
    public void stopDrive() {
        driveMotor.stopMotor();
    }

    @Override
    public void stopSteer() {
        steerMotor.stopMotor();
    }
}
