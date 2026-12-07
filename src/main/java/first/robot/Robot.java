package first.robot;

import static first.robot.constants.SwerveConstants.*;
import static first.robot.constants.VisionConstants.*;

import com.ctre.phoenix6.CANBus;
import first.robot.constants.AkitConstants;
import first.robot.constants.ControllerConstants;
import first.robot.mechanisms.Superstructure;
import first.robot.mechanisms.drive.GyroIO;
import first.robot.mechanisms.drive.GyroIOPigeon2;
import first.robot.mechanisms.drive.ModuleIO;
import first.robot.mechanisms.drive.ModuleIOSim;
import first.robot.mechanisms.drive.ModuleIOTalonFX;
import first.robot.mechanisms.drive.SwerveSubsystem;
import first.robot.mechanisms.elevator.ElevatorIO;
import first.robot.mechanisms.elevator.ElevatorIOSim;
import first.robot.mechanisms.elevator.ElevatorIOTalonFX;
import first.robot.mechanisms.roller.RollerIO;
import first.robot.mechanisms.roller.RollerIOSim;
import first.robot.mechanisms.roller.RollerIOTalonFX;
import first.robot.mechanisms.vision.VisionIO;
import first.robot.mechanisms.vision.VisionIOPhotonVision;
import first.robot.mechanisms.vision.VisionIOPhotonVisionSim;
import first.robot.mechanisms.vision.VisionSubsystem;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualSenseController;
import org.wpilib.hardware.bus.CANPort;

public class Robot extends LoggedOpModeRobot {
  //public so opmodes can use them
  public final SwerveSubsystem swerve;
  public final Superstructure superstructure; //elevator + rollers
  public final VisionSubsystem vision;
  public final CommandDualSenseController controller =
      new CommandDualSenseController(ControllerConstants.CONTROLLER_PORT);

  public Robot() {
    // ADVANTAGEKIT LOGGING:
    Logger.recordMetadata("ProjectName", "2027-Shop-Project-4th-Period");

    switch (AkitConstants.CURRENT_MODE) {
      case REAL:
        //real robot: save logs + live data to advantagescope
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case SIM:
        //sim: live data to advantagescope
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case REPLAY:
        //replay: reads old log, writes new one ending in _sim
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }
    Logger.start();

    // REAL, SIM, OR REPLAY FOR EACH MECHANISM:
    switch (AkitConstants.CURRENT_MODE) {
      case REAL:
        //one CAN bus for the whole robot, passed into every real hardware class
        //systemcore CAN port everything is plugged into (placeholder)
        CANBus canBus = new CANBus(CANPort.CAN_S0);

        swerve =
            new SwerveSubsystem(
                new GyroIOPigeon2(canBus),
                new ModuleIOTalonFX(
                    canBus, FL_DRIVE_ID, FL_STEER_ID, FL_ENCODER_ID, FL_ENCODER_OFFSET),
                new ModuleIOTalonFX(
                    canBus, FR_DRIVE_ID, FR_STEER_ID, FR_ENCODER_ID, FR_ENCODER_OFFSET),
                new ModuleIOTalonFX(
                    canBus, BL_DRIVE_ID, BL_STEER_ID, BL_ENCODER_ID, BL_ENCODER_OFFSET),
                new ModuleIOTalonFX(
                    canBus, BR_DRIVE_ID, BR_STEER_ID, BR_ENCODER_ID, BR_ENCODER_OFFSET));
        superstructure =
            new Superstructure(new ElevatorIOTalonFX(canBus), new RollerIOTalonFX(canBus));
        vision =
            new VisionSubsystem(
                swerve::addVisionMeasurement,
                new VisionIOPhotonVision(FRONT_LEFT_CAMERA_NAME, ROBOT_TO_FRONT_LEFT_CAMERA),
                new VisionIOPhotonVision(FRONT_RIGHT_CAMERA_NAME, ROBOT_TO_FRONT_RIGHT_CAMERA),
                new VisionIOPhotonVision(BACK_CAMERA_NAME, ROBOT_TO_BACK_CAMERA));
        break;

      case SIM:
        //no sim gyro, swerve gets the angle from the wheels
        swerve =
            new SwerveSubsystem(
                new GyroIO() {},
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        superstructure = new Superstructure(new ElevatorIOSim(), new RollerIOSim());
        vision =
            new VisionSubsystem(
                swerve::addVisionMeasurement,
                new VisionIOPhotonVisionSim(
                    FRONT_LEFT_CAMERA_NAME, ROBOT_TO_FRONT_LEFT_CAMERA, swerve::getPose),
                new VisionIOPhotonVisionSim(
                    FRONT_RIGHT_CAMERA_NAME, ROBOT_TO_FRONT_RIGHT_CAMERA, swerve::getPose),
                new VisionIOPhotonVisionSim(BACK_CAMERA_NAME, ROBOT_TO_BACK_CAMERA, swerve::getPose));
        break;

      default:
        //replay: empty IO, data comes from the log
        swerve =
            new SwerveSubsystem(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        superstructure = new Superstructure(new ElevatorIO() {}, new RollerIO() {});
        vision =
            new VisionSubsystem(
                swerve::addVisionMeasurement, new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
        break;
    }
  }

  //runs every 20ms
  @Override
  public void robotPeriodic() {
    //runs commands v3 (buttons, commands, mechanism periodics)
    Scheduler.getDefault().run();
  }
}