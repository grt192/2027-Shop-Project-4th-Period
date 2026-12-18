package first.robot;

import static first.robot.constants.VisionConstants.*;

import com.ctre.phoenix6.CANBus;
import first.robot.constants.AkitConstants;
import first.robot.constants.ControllerConstants;
import first.robot.constants.DriveConstants;
import first.robot.constants.RobotConstants;
import first.robot.mechanisms.Superstructure;
import first.robot.mechanisms.drive.Drive;
import first.robot.mechanisms.drive.GyroIO;
import first.robot.mechanisms.drive.GyroIOPigeon2;
import first.robot.mechanisms.drive.ModuleIO;
import first.robot.mechanisms.drive.ModuleIOSim;
import first.robot.mechanisms.drive.ModuleIOTalonFX;
import first.robot.mechanisms.elevator.ElevatorIO;
import first.robot.mechanisms.elevator.ElevatorIOSim;
import first.robot.mechanisms.elevator.ElevatorIOTalonFX;
import first.robot.mechanisms.roller.RollerIO;
import first.robot.mechanisms.roller.RollerIOSim;
import first.robot.mechanisms.roller.RollerIOTalonFX;
import first.robot.mechanisms.vision.Vision;
import first.robot.mechanisms.vision.VisionCamera;
import first.robot.mechanisms.vision.VisionIO;
import first.robot.mechanisms.vision.VisionIOPhoton;
import first.utils.PhoenixUtil;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualSenseController;
import org.wpilib.system.Timer;

public class Robot extends LoggedOpModeRobot {
    // public so opmodes can use them
    public final Drive drive;
    public final Superstructure superstructure; // elevator + rollers
    public final Vision vision;
    public final CommandDualSenseController controller =
        new CommandDualSenseController(ControllerConstants.CONTROLLER_PORT);

    public Robot() {
        // ADVANTAGEKIT LOGGING:
        Logger.recordMetadata("ProjectName", "2027-Shop-Project-4th-Period");

        switch (AkitConstants.CURRENT_MODE) {
            case REAL:
                // real robot: save logs + live data to advantagescope
                Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs"));
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case SIM:
                // sim: live data to advantagescope
                Logger.addDataReceiver(new NT4Publisher());
                break;
            case REPLAY:
                // replay: reads old log, writes new one ending in _sim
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
                // CAN bus for the elevator + rollers (port set in RobotConstants)
                // swerve + gyro ports are also set in RobotConstants
                CANBus canBus = new CANBus(RobotConstants.MECH_CAN_PORT);

                if (RobotConstants.SWERVE_ENABLED) {
                    drive =
                        new Drive(
                            new GyroIOPigeon2(),
                            new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[0]),
                            new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[1]),
                            new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[2]),
                            new ModuleIOTalonFX(DriveConstants.MODULE_CONFIGS[3]));
                } else {
                    // swerve turned off: empty IO, nothing is sent to the swerve motors or pigeon
                    drive =
                        new Drive(
                            new GyroIO() {},
                            new ModuleIO() {},
                            new ModuleIO() {},
                            new ModuleIO() {},
                            new ModuleIO() {});
                }
                superstructure =
                    new Superstructure(new ElevatorIOTalonFX(canBus), new RollerIOTalonFX(canBus));
                vision =
                    createVision(
                        new VisionIOPhoton(FRONT_LEFT_CAMERA),
                        new VisionIOPhoton(FRONT_RIGHT_CAMERA),
                        new VisionIOPhoton(BACK_CAMERA));
                break;

            case SIM:
                // no sim gyro, Drive gets the turning from the wheels instead
                drive =
                    new Drive(
                        new GyroIO() {},
                        new ModuleIOSim(),
                        new ModuleIOSim(),
                        new ModuleIOSim(),
                        new ModuleIOSim());
                superstructure = new Superstructure(new ElevatorIOSim(), new RollerIOSim());
                vision = createVision(new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
                break;

            default:
                // replay: empty IO, data comes from the log
                drive =
                    new Drive(
                        new GyroIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {});
                superstructure = new Superstructure(new ElevatorIO() {}, new RollerIO() {});
                vision = createVision(new VisionIO() {}, new VisionIO() {}, new VisionIO() {});
                break;
        }

        // when odometry gets reset, vision forgets its old heading history
        drive.setPoseResetListener(
            pose -> vision.resetHeading(Timer.getTimestamp(), pose.getRotation()));
        // stands still when nothing else is driving
        drive.setDefaultCommand(drive.stopCommand());
    }

    private Vision createVision(VisionIO frontLeft, VisionIO frontRight, VisionIO back) {
        return new Vision(
            drive::addVisionMeasurement,
            drive::getRotation,
            new VisionCamera(frontLeft, FRONT_LEFT_CAMERA),
            new VisionCamera(frontRight, FRONT_RIGHT_CAMERA),
            new VisionCamera(back, BACK_CAMERA));
    }

    // runs every 20ms
    @Override
    public void robotPeriodic() {
        // reads all CAN sensor values for this loop
        PhoenixUtil.refreshAllStatusSignals();
        // runs commands v3 (buttons, commands, mechanism periodics)
        Scheduler.getDefault().run();
    }
}
