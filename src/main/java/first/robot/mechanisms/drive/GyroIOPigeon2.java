package first.robot.mechanisms.drive;

import static first.robot.constants.SwerveConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;

public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon;
  private final BaseStatusSignal yaw; //degrees
  private final BaseStatusSignal yawVelocity; //degrees/sec

  //canBus comes from Robot.java (one CAN bus for the whole robot)
  public GyroIOPigeon2(CANBus canBus) {
    pigeon = new Pigeon2(PIGEON_ID, canBus);
    pigeon.getConfigurator().apply(new Pigeon2Configuration());
    pigeon.getConfigurator().setYaw(0.0);

    yaw = pigeon.getYaw();
    yawVelocity = pigeon.getAngularVelocityZWorld();
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).isOK();
    inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
    inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());
  }
}