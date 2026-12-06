package first.robot.opmodes;

import static first.robot.constants.ElevatorConstants.*;

import first.robot.Robot;
import first.robot.commands.ScoringCommands;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

//main teleop: one PS5 controller
//@Teleop makes it show up in the driver station teleop list
//bindings made here only exist while this opmode is running
@Teleop(name = "Main Teleop")
public class MainTeleop implements OpMode {

  //which shelf R1 scores on (changes when you press d-pad right or up)
  private double selectedShelfHeight = HIGH_SHELF_HEIGHT;

  public MainTeleop(Robot robot) {
    var controller = robot.controller;
    var elevator = robot.elevator;
    var roller = robot.roller;

    //left + right sticks are saved for swerve driving (added later)

    //---- d-pad: elevator heights (press once) ----
    controller.dpadDown().onTrue(elevator.goHome());
    controller.dpadLeft().onTrue(elevator.goToHumanIntake());
    controller.dpadRight().onTrue(elevator.goToLowShelf());
    controller.dpadUp().onTrue(elevator.goToHighShelf());

    //d-pad right/up also remember which shelf R1 scores on
    controller.dpadRight().onTrue(selectShelf(LOW_SHELF_HEIGHT, "SelectLowShelf"));
    controller.dpadUp().onTrue(selectShelf(HIGH_SHELF_HEIGHT, "SelectHighShelf"));

    //---- triggers: manual rollers (hold) ----
    controller.R2().whileTrue(roller.intake());
    controller.L2().whileTrue(roller.outtake());

    //---- bumpers: full sequences (hold, let go to stop) ----
    //L1: elevator to human intake height, then intake
    controller.L1().whileTrue(ScoringCommands.fullIntake(elevator, roller));
    //R1: elevator to the selected shelf, then spit the game piece out
    controller.R1().whileTrue(
        ScoringCommands.fullScore(elevator, roller, () -> selectedShelfHeight));
  }

  //tiny command that just saves which shelf was picked (uses no mechanisms, finishes instantly)
  private Command selectShelf(double height, String name) {
    return Command.noRequirements(coroutine -> selectedShelfHeight = height).named(name);
  }
}