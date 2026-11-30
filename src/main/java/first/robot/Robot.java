package first.robot;

import first.robot.constants.ControllerConstants;
import first.robot.mechanisms.Elevator;
import first.robot.mechanisms.EndEffector;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualSenseController;
import org.wpilib.framework.OpModeRobot;


public class Robot extends OpModeRobot {

  //public so that OpModes can use them bc this robot object is passed in
  public final Elevator elevator = new Elevator();
  public final EndEffector endEffector = new EndEffector();

  // CommandDualSenseController = the PS5 controller in Commands v3
  public final CommandDualSenseController controller =
      new CommandDualSenseController(ControllerConstants.MECH_CONTROLLER_PORT);


  //replaces robotInit(), runs once when the robot code starts
  public Robot() {
   
    //default commands run whenever no other commands is using that mech
    elevator.setDefaultCommand(elevator.stop());
    endEffector.setDefaultCommand(endEffector.stop());
  }


  //runs every 20 ms in any mode
  @Override
  public void robotPeriodic() {
  
    //runs commands and checks buttons
    Scheduler.getDefault().run();
  }
}