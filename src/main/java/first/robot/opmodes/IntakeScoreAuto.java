package first.robot.opmodes;

import static first.robot.constants.AutoConstants.*;
import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import first.robot.commands.DriveCommands;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

@Autonomous(name = "Intake + Score")
public class IntakeScoreAuto implements OpMode {
  //true once the robot is enabled
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public IntakeScoreAuto(Robot robot) {
    //starts the routine when auto is enabled
    enabled.onTrue(intakeAndScore(robot));
  }

  //start -> human station -> intake -> high shelf -> score -> elevator home
  private Command intakeAndScore(Robot robot) {
    var swerve = robot.swerve;
    var elevator = robot.elevator;
    var roller = robot.roller;

    return Command.noRequirements(coroutine -> {
          //tell odometry where the robot starts
          swerve.setPose(START_POSE);

          //drive to human station while raising the elevator
          coroutine.awaitAll(
              DriveCommands.driveToPose(swerve, () -> HUMAN_STATION_POSE, "Auto.ToHumanStation"),
              elevator.goToHumanIntake());

          //intake for a set time
          coroutine.await(roller.intake().withTimeout(Seconds.of(AUTO_INTAKE_SECONDS)));

          //drive to high shelf while raising the elevator
          coroutine.awaitAll(
              DriveCommands.driveToPose(swerve, () -> HIGH_SHELF_POSE, "Auto.ToHighShelf"),
              elevator.goToHighShelf());

          //outtake for a set time
          coroutine.await(roller.outtake().withTimeout(Seconds.of(AUTO_OUTTAKE_SECONDS)));

          //elevator back down
          coroutine.await(elevator.goHome());
        })
        .named("Auto.IntakeScore");
  }
}