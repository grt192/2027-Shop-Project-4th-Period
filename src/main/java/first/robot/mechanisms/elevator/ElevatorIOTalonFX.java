package first.robot.mechanisms.elevator;

import static first.robot.constants.ElevatorConstants.*;
import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

// real elevator hardware: two talonfx motors (leader + follower) and a CANrange
// everything here is in motor rotations (no meters)
public class ElevatorIOTalonFX implements ElevatorIO {
    private final TalonFX leader;
    private final TalonFX follower;
    private final CANrange canrange;

    // control requests are reused every loop
    private final PositionVoltage positionRequest = new PositionVoltage(0).withSlot(0);
    private final VoltageOut voltageRequest = new VoltageOut(0);
    private final NeutralOut stopRequest = new NeutralOut();

    // status signals = values the devices send back to us
    private final BaseStatusSignal position;
    private final BaseStatusSignal velocity;
    private final BaseStatusSignal appliedVolts;
    private final BaseStatusSignal leaderCurrent;
    private final BaseStatusSignal followerCurrent;
    private final BaseStatusSignal canrangeDistance;
    private final BaseStatusSignal canrangeSignalStrength;

    // canBus comes from Robot.java (one CAN bus for the whole robot)
    public ElevatorIOTalonFX(CANBus canBus) {
        leader = new TalonFX(LEADER_ID, canBus);
        follower = new TalonFX(FOLLOWER_ID, canBus);
        canrange = new CANrange(CANRANGE_ID, canBus);

        TalonFXConfiguration config = new TalonFXConfiguration();

        // brake mode so the elevator doesnt free-fall when stopped
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = LEADER_INVERTED;

        // no SensorToMechanismRatio, so the encoder reads plain motor rotations

        // PID gains (slot 0) in volts per motor rotation
        // kG + Elevator_Static adds constant voltage to fight gravity
        config.Slot0.kP = KP;
        config.Slot0.kI = KI;
        config.Slot0.kD = KD;
        config.Slot0.kG = KG;
        config.Slot0.GravityType = GravityTypeValue.Elevator_Static;

        // safety limits for current and voltage
        config.CurrentLimits
            .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
            .withStatorCurrentLimitEnable(true);
        config.Voltage
            .withPeakForwardVoltage(Volts.of(MAX_VOLTAGE))
            .withPeakReverseVoltage(Volts.of(-MAX_VOLTAGE));

        // soft limits (motor rotations): the motor itself wont push past these
        // forward = up, reverse = down (the follower copies the leader, so its covered too)
        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = MAX_ROTATIONS;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
        config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = MIN_ROTATIONS;

        leader.getConfigurator().apply(config);
        follower.getConfigurator().apply(config);

        // follower copies the leader
        follower.setControl(new Follower(LEADER_ID, FOLLOWER_ALIGNMENT));

        // CANrange setup: ignore weak readings
        CANrangeConfiguration canrangeConfig = new CANrangeConfiguration();
        canrangeConfig.ProximityParams.MinSignalStrengthForValidMeasurement =
            CANRANGE_MIN_SIGNAL_STRENGTH;
        canrange.getConfigurator().apply(canrangeConfig);

        // ZERO: elevator is all the way down when the code starts, so that = 0 rotations
        // (this is the only time the encoder gets zeroed)
        leader.setPosition(0.0);

        position = leader.getPosition();
        velocity = leader.getVelocity();
        appliedVolts = leader.getMotorVoltage();
        leaderCurrent = leader.getStatorCurrent();
        followerCurrent = follower.getStatorCurrent();
        canrangeDistance = canrange.getDistance();
        canrangeSignalStrength = canrange.getSignalStrength();
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        // refresh all signals at once, isOK() tells us if the device answered
        inputs.leaderConnected =
            BaseStatusSignal.refreshAll(position, velocity, appliedVolts, leaderCurrent).isOK();
        inputs.followerConnected = BaseStatusSignal.refreshAll(followerCurrent).isOK();
        inputs.canrangeConnected =
            BaseStatusSignal.refreshAll(canrangeDistance, canrangeSignalStrength).isOK();

        inputs.positionRotations = position.getValueAsDouble();
        inputs.velocityRotationsPerSec = velocity.getValueAsDouble();
        inputs.appliedVolts = appliedVolts.getValueAsDouble();
        inputs.leaderCurrentAmps = leaderCurrent.getValueAsDouble();
        inputs.followerCurrentAmps = followerCurrent.getValueAsDouble();

        // raw CANrange distance, the subsystem turns it into a height
        inputs.canrangeDistanceMeters = canrangeDistance.getValueAsDouble();
        inputs.canrangeValid =
            inputs.canrangeConnected
                && canrangeSignalStrength.getValueAsDouble() >= CANRANGE_MIN_SIGNAL_STRENGTH;
    }

    @Override
    public void setTargetRotations(double rotations) {
        leader.setControl(positionRequest.withPosition(rotations));
    }

    @Override
    public void setVoltage(double volts) {
        // the talonfx soft limits still block this past the top/bottom
        leader.setControl(voltageRequest.withOutput(volts));
    }

    @Override
    public void stop() {
        leader.setControl(stopRequest);
    }

    @Override
    public void resetRotations(double rotations) {
        leader.setPosition(rotations);
    }
}
