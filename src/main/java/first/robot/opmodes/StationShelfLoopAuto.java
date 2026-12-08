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

//loops between the human station and the high shelf until auto ends
//uses paths drawn in the pathplanner app instead of driveToPose
@Autonomous(name = "Station Shelf Loop")
public class StationShelfLoopAuto implements OpMode {
  //path file names (src/main/deploy/pathplanner/paths/NAME.path)
  private static final String START_TO_STATION = "StartToHPS";
  private static final String STATION_TO_SHELF = "HPSToShelf";
  private static final String SHELF_TO_STATION = "ShelfToHPS";

  //true once the robot is enabled
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public StationShelfLoopAuto(Robot robot) {
    //load the path files when this opmode is picked, so a missing file shows an error before enabling
    DriveCommands.loadPath(START_TO_STATION);
    DriveCommands.loadPath(STATION_TO_SHELF);
    DriveCommands.loadPath(SHELF_TO_STATION);

    //starts the routine when auto is enabled
    enabled.onTrue(stationShelfLoop(robot));
  }

  //start -> human station -> (intake -> high shelf -> score -> human station) forever
  private Command stationShelfLoop(Robot robot) {
    var swerve = robot.drive;
    var superstructure = robot.superstructure; //elevator + rollers

    return Command.noRequirements(coroutine -> {
          //tell odometry the robot is sitting at the start of the first path
          DriveCommands.resetToPathStart(swerve, START_TO_STATION);

          //drive to the human station while raising the elevator
          coroutine.awaitAll(
              DriveCommands.followPath(swerve, START_TO_STATION),
              superstructure.goToHumanIntake());

          //every await below pauses this command, so the loop never freezes the robot
          while (true) {
            //intake for a set time
            coroutine.await(superstructure.intake().withTimeout(Seconds.of(AUTO_INTAKE_SECONDS)));

            //drive to the high shelf while raising the elevator
            coroutine.awaitAll(
                DriveCommands.followPath(swerve, STATION_TO_SHELF),
                superstructure.goToHighShelf());

            //outtake for a set time
            coroutine.await(superstructure.outtake().withTimeout(Seconds.of(AUTO_OUTTAKE_SECONDS)));

            //drive back to the human station while lowering the elevator
            coroutine.awaitAll(
                DriveCommands.followPath(swerve, SHELF_TO_STATION),
                superstructure.goToHumanIntake());
          }
        })
        .named("Auto.StationShelfLoop");
  }
}
