package first.robot.mechanisms.roller;

import static first.robot.constants.RollerConstants.*;
import static org.wpilib.units.Units.Amps;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

// real roller hardware: two talonfx motors, each with its own motor, spinning the same way
public class RollerIOTalonFX implements RollerIO {
    private final TalonFX topRoller;
    private final TalonFX bottomRoller;

    // control requests are reused every loop (one per motor)
    private final VoltageOut topRequest = new VoltageOut(0);
    private final VoltageOut bottomRequest = new VoltageOut(0);
    private final NeutralOut stopRequest = new NeutralOut();

    // status signals = values the motors send back to us
    private final BaseStatusSignal topVelocity;
    private final BaseStatusSignal topVolts;
    private final BaseStatusSignal topCurrent;
    private final BaseStatusSignal bottomVelocity;
    private final BaseStatusSignal bottomVolts;
    private final BaseStatusSignal bottomCurrent;

    // canBus comes from Robot.java (one CAN bus for the whole robot)
    public RollerIOTalonFX(CANBus canBus) {
        topRoller = new TalonFX(TOP_ROLLER_ID, canBus);
        bottomRoller = new TalonFX(BOTTOM_ROLLER_ID, canBus);

        topRoller.getConfigurator().apply(makeConfig(TOP_ROLLER_INVERTED));
        bottomRoller.getConfigurator().apply(makeConfig(BOTTOM_ROLLER_INVERTED));

        topVelocity = topRoller.getVelocity();
        topVolts = topRoller.getMotorVoltage();
        topCurrent = topRoller.getStatorCurrent();
        bottomVelocity = bottomRoller.getVelocity();
        bottomVolts = bottomRoller.getMotorVoltage();
        bottomCurrent = bottomRoller.getStatorCurrent();
    }

    // same settings for both motors except direction
    private TalonFXConfiguration makeConfig(InvertedValue inverted) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = inverted;
        config.CurrentLimits
            .withStatorCurrentLimit(Amps.of(STATOR_CURRENT_LIMIT_AMPS))
            .withStatorCurrentLimitEnable(true);
        return config;
    }

    @Override
    public void updateInputs(RollerIOInputs inputs) {
        // refresh all signals at once, isOK() tells us if the motor answered
        inputs.topConnected = BaseStatusSignal.refreshAll(topVelocity, topVolts, topCurrent).isOK();
        inputs.bottomConnected =
            BaseStatusSignal.refreshAll(bottomVelocity, bottomVolts, bottomCurrent).isOK();

        inputs.topVelocityRotPerSec = topVelocity.getValueAsDouble();
        inputs.topAppliedVolts = topVolts.getValueAsDouble();
        inputs.topCurrentAmps = topCurrent.getValueAsDouble();
        inputs.bottomVelocityRotPerSec = bottomVelocity.getValueAsDouble();
        inputs.bottomAppliedVolts = bottomVolts.getValueAsDouble();
        inputs.bottomCurrentAmps = bottomCurrent.getValueAsDouble();
    }

    @Override
    public void setVoltage(double volts) {
        topRoller.setControl(topRequest.withOutput(volts));
        bottomRoller.setControl(bottomRequest.withOutput(volts));
    }

    @Override
    public void stop() {
        topRoller.setControl(stopRequest);
        bottomRoller.setControl(stopRequest);
    }
}
