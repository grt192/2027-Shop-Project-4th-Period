package first.robot;

import first.robot.constants.ControllerConstants;
import first.robot.mechanisms.Elevator;
import first.robot.mechanisms.EndEffector;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandDualSenseController;
import org.wpilib.framework.OpModeRobot;

/**
 * The top-level robot class. In 2027 this replaces both the old Robot (TimedRobot) and
 * RobotContainer: it just creates the hardware and runs the scheduler.
 *
 * <p>Button bindings now live in the teleop OpMode (opmodes/MainTeleop.java), and autos are their
 * own classes too (opmodes/DoNothingAuto.java). OpModeRobot finds them automatically because they
 * have @Teleop / @Autonomous on them and are inside this package.
 */
public class Robot extends OpModeRobot {
  // "public final" so the OpModes can use them (they get this Robot object passed in).
  public final Elevator elevator = new Elevator();
  public final EndEffector endEffector = new EndEffector();

  // CommandDualSenseController = the PS5 controller in Commands v3
  // (it was CommandPS5Controller in 2026).
  public final CommandDualSenseController controller =
      new CommandDualSenseController(ControllerConstants.MECH_CONTROLLER_PORT);

  /** Runs once when the robot code starts. (robotInit() was removed in 2027. Use this instead.) */
  public Robot() {
    // Default commands run whenever no other command is using that mechanism.
    elevator.setDefaultCommand(elevator.stop());
    endEffector.setDefaultCommand(endEffector.stop());
  }

  /** Runs every 20 ms no matter what mode the robot is in. */
  @Override
  public void robotPeriodic() {
    // Polls buttons and runs commands. Without this line, nothing happens!
    Scheduler.getDefault().run();
  }
}