package first.robot.mechanisms.drive;

import static first.utils.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import first.robot.constants.DriveConstants;
import first.utils.PhoenixUtil;
import java.util.List;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Temperature;

public class GyroIOPigeon2 implements GyroIO {
    private final Pigeon2 pigeon;

    private final StatusSignal<Angle> yaw;
    private final StatusSignal<AngularVelocity> yawVelocity;
    private final StatusSignal<Angle> pitch;
    private final StatusSignal<Angle> roll;
    private final StatusSignal<Temperature> temp;
    private final List<BaseStatusSignal> signals;

    public GyroIOPigeon2(int id, CANPort canPort) {
        pigeon = new Pigeon2(id, new CANBus(canPort));

        tryUntilOk(5, () -> pigeon.getConfigurator().apply(new Pigeon2Configuration(), 0.25));
        tryUntilOk(5, () -> pigeon.setYaw(0.0, 0.25));

        yaw = pigeon.getYaw(false);
        yawVelocity = pigeon.getAngularVelocityZWorld(false);
        pitch = pigeon.getPitch(false);
        roll = pigeon.getRoll(false);
        temp = pigeon.getTemperature(false);
        signals = List.of(yaw, yawVelocity, pitch, roll, temp);

        tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(DriveConstants.STATUS_FREQUENCY_HZ, yaw, yawVelocity, pitch, roll));
        tryUntilOk(5, () -> BaseStatusSignal.setUpdateFrequencyForAll(4.0, temp));
        tryUntilOk(5, () -> pigeon.optimizeBusUtilization());

        PhoenixUtil.registerSignals(canPort, signals);
    }

    public GyroIOPigeon2() {
        this(DriveConstants.Gyro.PIGEON_ID, DriveConstants.Gyro.CAN_PORT);
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.yawPositionRot = yaw.getValueAsDouble() / 360.0;
        inputs.yawVelocityRPS = yawVelocity.getValueAsDouble() / 360.0;
        inputs.pitchPositionRot = pitch.getValueAsDouble() / 360.0;
        inputs.rollPositionRot = roll.getValueAsDouble() / 360.0;
        inputs.tempC = temp.getValueAsDouble();
        inputs.connected = BaseStatusSignal.isAllGood(signals);
    }

    @Override
    public void setYaw(double yawRot) {
        tryUntilOk(5, () -> pigeon.setYaw(yawRot * 360.0, 0.25));
    }
}
