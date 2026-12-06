package first.robot.commands;

import first.robot.mechanisms.elevator.ElevatorSubsystem;
import first.robot.mechanisms.roller.RollerSubsystem;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;

//combined commands that use more than one mechanism
//(drive steps like "drive to the human intake station" get added here once swerve is in)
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
}