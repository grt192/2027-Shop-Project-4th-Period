package first.robot;

import first.robot.constants.AkitConstants;
import first.robot.constants.ControllerConstants;
import first.robot.mechanisms.elevator.ElevatorIO;
import first.robot.mechanisms.elevator.ElevatorIOSim;
import first.robot.mechanisms.elevator.ElevatorIOTalonFX;
import first.robot.mechanisms.elevator.ElevatorSubsystem;
import first.robot.mechanisms.roller.RollerIO;
import first.robot.mechanisms.roller.RollerIOSim;
import first.robot.mechanisms.roller.RollerIOTalonFX;
import first.robot.mechanisms.roller.RollerSubsystem;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualSenseController;

//top-level robot class: sets up advantagekit logging and creates all the mechanisms
//LoggedOpModeRobot = advantagekit's version of OpModeRobot (finds @Teleop/@Autonomous classes the same way)
//button bindings live in opmodes/MainTeleop.java
public class Robot extends LoggedOpModeRobot {
  //public so the opmodes can use them
  public final ElevatorSubsystem elevator;
  public final RollerSubsystem roller;
  public final CommandDualSenseController controller =
      new CommandDualSenseController(ControllerConstants.CONTROLLER_PORT);

  public Robot() {
    //---- advantagekit logging setup ----
    Logger.recordMetadata("ProjectName", "2027-Shop-Project-4th-Period");

    switch (AkitConstants.CURRENT_MODE) {
      case REAL:
        //real robot: save logs to a USB stick and send live data to advantagescope
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case SIM:
        //simulation: send live data to advantagescope
        Logger.addDataReceiver(new NT4Publisher());
        break;
      case REPLAY:
        //replay: read an old log and write a new one with "_sim" added to the name
        setUseTiming(false); //run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }
    Logger.start();

    //---- pick real hardware, sim, or replay for each mechanism ----
    switch (AkitConstants.CURRENT_MODE) {
      case REAL:
        elevator = new ElevatorSubsystem(new ElevatorIOTalonFX());
        roller = new RollerSubsystem(new RollerIOTalonFX());
        break;
      case SIM:
        elevator = new ElevatorSubsystem(new ElevatorIOSim());
        roller = new RollerSubsystem(new RollerIOSim());
        break;
      default:
        //replay: empty IO, all the data comes from the log file
        elevator = new ElevatorSubsystem(new ElevatorIO() {});
        roller = new RollerSubsystem(new RollerIO() {});
        break;
    }
  }

  //runs every 20ms in every mode
  @Override
  public void robotPeriodic() {
    //runs the commands v3 scheduler (polls buttons, runs commands + each mechanism's periodic)
    Scheduler.getDefault().run();
  }
}