package first.robot.mechanisms.drive;

import static first.robot.constants.SwerveConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

public class ModuleIOTalonFX implements ModuleIO {
  private final TalonFX driveMotor;
  private final TalonFX steerMotor;
  private final CANcoder encoder;

  private final VelocityVoltage driveRequest = new VelocityVoltage(0.0);
  private final PositionVoltage steerRequest = new PositionVoltage(0.0);
  private final NeutralOut stopRequest = new NeutralOut();

  private final BaseStatusSignal drivePosition;
  private final BaseStatusSignal driveVelocity;
  private final BaseStatusSignal driveVolts;
  private final BaseStatusSignal driveCurrent;
  private final BaseStatusSignal steerPosition;
  private final BaseStatusSignal steerVolts;
  private final BaseStatusSignal steerCurrent;
  private final BaseStatusSignal encoderPosition;

  //canBus comes from Robot.java (one CAN bus for the whole robot)
  public ModuleIOTalonFX(
      CANBus canBus, int driveId, int steerId, int encoderId, double encoderOffset) {
    driveMotor = new TalonFX(driveId, canBus);
    steerMotor = new TalonFX(steerId, canBus);
    encoder = new CANcoder(encoderId, canBus);

    //CANcoder: offset so 0 = wheel forward
    CANcoderConfiguration encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = encoderOffset;
    encoderConfig.MagnetSensor.SensorDirection = SensorDirectionValue.CounterClockwise_Positive;
    encoder.getConfigurator().apply(encoderConfig);

    //drive motor: velocity PID, reads in wheel rotations
    TalonFXConfiguration driveConfig = new TalonFXConfiguration();
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    driveConfig.MotorOutput.Inverted = DRIVE_INVERTED;
    driveConfig.Feedback.SensorToMechanismRatio = DRIVE_GEAR_RATIO;
    driveConfig.Slot0.kP = DRIVE_KP;
    driveConfig.Slot0.kS = DRIVE_KS;
    driveConfig.Slot0.kV = DRIVE_KV;
    driveConfig.CurrentLimits.StatorCurrentLimit = DRIVE_CURRENT_LIMIT_AMPS;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    driveMotor.getConfigurator().apply(driveConfig);
    driveMotor.setPosition(0.0);

    //steer motor: position PID with the CANcoder, wraps around
    TalonFXConfiguration steerConfig = new TalonFXConfiguration();
    steerConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    steerConfig.MotorOutput.Inverted = STEER_INVERTED;
    steerConfig.Feedback.FeedbackRemoteSensorID = encoderId;
    steerConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.RemoteCANcoder;
    steerConfig.Feedback.RotorToSensorRatio = STEER_GEAR_RATIO;
    steerConfig.ClosedLoopGeneral.ContinuousWrap = true;
    steerConfig.Slot0.kP = STEER_KP;
    steerConfig.Slot0.kD = STEER_KD;
    steerConfig.CurrentLimits.StatorCurrentLimit = STEER_CURRENT_LIMIT_AMPS;
    steerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    steerMotor.getConfigurator().apply(steerConfig);

    drivePosition = driveMotor.getPosition();
    driveVelocity = driveMotor.getVelocity();
    driveVolts = driveMotor.getMotorVoltage();
    driveCurrent = driveMotor.getStatorCurrent();
    steerPosition = steerMotor.getPosition();
    steerVolts = steerMotor.getMotorVoltage();
    steerCurrent = steerMotor.getStatorCurrent();
    encoderPosition = encoder.getAbsolutePosition();
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    inputs.driveConnected =
        BaseStatusSignal.refreshAll(drivePosition, driveVelocity, driveVolts, driveCurrent).isOK();
    inputs.steerConnected = BaseStatusSignal.refreshAll(steerPosition, steerVolts, steerCurrent).isOK();
    inputs.encoderConnected = BaseStatusSignal.refreshAll(encoderPosition).isOK();

    //wheel rotations to radians
    inputs.drivePositionRad = Units.rotationsToRadians(drivePosition.getValueAsDouble());
    inputs.driveVelocityRadPerSec = Units.rotationsToRadians(driveVelocity.getValueAsDouble());
    inputs.driveAppliedVolts = driveVolts.getValueAsDouble();
    inputs.driveCurrentAmps = driveCurrent.getValueAsDouble();

    inputs.steerPosition = Rotation2d.fromRotations(steerPosition.getValueAsDouble());
    inputs.steerAppliedVolts = steerVolts.getValueAsDouble();
    inputs.steerCurrentAmps = steerCurrent.getValueAsDouble();
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    driveMotor.setControl(driveRequest.withVelocity(Units.radiansToRotations(velocityRadPerSec)));
  }

  @Override
  public void setSteerPosition(Rotation2d angle) {
    steerMotor.setControl(steerRequest.withPosition(angle.getRotations()));
  }

  @Override
  public void stop() {
    driveMotor.setControl(stopRequest);
    steerMotor.setControl(stopRequest);
  }
}