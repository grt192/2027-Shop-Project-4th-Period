package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;


//shows up in Driver Station teleop dropdown
//bidnings only exist when this opmode is running
@Teleop(name = "Main Teleop")
public class MainTeleop implements OpMode {
  public MainTeleop(Robot robot) {
    // Elevator: press L1 to go to the high preset & press R1 to go back to the low preset
    robot.controller.L1().onTrue(robot.elevator.goHigh());
    robot.controller.R1().onTrue(robot.elevator.goLow());

    // End effector: HOLD R2 to intake, HOLD L2 to spit the game piece out.
    // Letting go cancels the command ==> default "stop" command takes over
    robot.controller.R2().whileTrue(robot.endEffector.intake());
    robot.controller.L2().whileTrue(robot.endEffector.outtake());
  }
}
