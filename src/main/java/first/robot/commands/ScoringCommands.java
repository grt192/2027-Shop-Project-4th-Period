package first.robot.commands;

import static first.robot.constants.AutoConstants.*;

import first.robot.mechanisms.drive.SwerveSubsystem;
import first.robot.mechanisms.elevator.ElevatorSubsystem;
import first.robot.mechanisms.roller.RollerSubsystem;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;

//combined commands that use more than one mechanism
public final class ScoringCommands {
  private ScoringCommands() {}

  //full intake: go to human intake height, THEN run the rollers inward until cancelled
  public static Command fullIntake(ElevatorSubsystem elevator, RollerSubsystem roller) {
    //noRequirements = this command doesnt own a mechanism itself, the commands inside do
    return Command.noRequirements(coroutine -> {
          coroutine.await(elevator.goToHumanIntake()); //wait until at intake height
          coroutine.await(roller.intake()); //then intake (runs until the button is released)
        })
        .named("FullIntake");
  }

  //full score: go to the chosen shelf height, THEN spit the game piece out until cancelled
  //shelfHeight is a supplier so the teleop can change which shelf is picked
  public static Command fullScore(
      ElevatorSubsystem elevator, RollerSubsystem roller, DoubleSupplier shelfHeight) {
    return Command.noRequirements(coroutine -> {
          coroutine.await(elevator.moveTo(shelfHeight.getAsDouble(), "Elevator.ScoreHeight"));
          coroutine.await(roller.outtake());
        })
        .named("FullScore");
  }

  // WITH AUTO DRIVING (assisted teleop):

  //drives to the human station WHILE raising the elevator, then intakes until cancelled
  public static Command autoDriveIntake(
      SwerveSubsystem swerve, ElevatorSubsystem elevator, RollerSubsystem roller) {
    return Command.noRequirements(coroutine -> {
          //awaitAll = do both at the same time, wait for both to finish
          coroutine.awaitAll(
              DriveCommands.driveToPose(swerve, () -> HUMAN_STATION_POSE, "DriveToHumanStation"),
              elevator.goToHumanIntake());
          coroutine.await(roller.intake());
        })
        .named("AutoDriveIntake");
  }

  //drives to the chosen shelf WHILE raising the elevator, then outtakes until cancelled
  public static Command autoDriveScore(
      SwerveSubsystem swerve,
      ElevatorSubsystem elevator,
      RollerSubsystem roller,
      Supplier<Pose2d> shelfPose,
      DoubleSupplier shelfHeight) {
    return Command.noRequirements(coroutine -> {
          coroutine.awaitAll(
              DriveCommands.driveToPose(swerve, shelfPose, "DriveToShelf"),
              elevator.moveTo(shelfHeight.getAsDouble(), "Elevator.ScoreHeight"));
          coroutine.await(roller.outtake());
        })
        .named("AutoDriveScore");
  }
}