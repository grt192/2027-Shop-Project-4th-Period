package first.robot.opmodes;

import static first.robot.constants.ElevatorConstants.*;

import first.robot.Robot;
import first.robot.commands.ScoringCommands;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;


@Teleop(name = "Main Teleop")
public class MainTeleop implements OpMode {

  //which shelf R1 scores on (changes when you press d-pad right or up)
  private double selectedShelfHeight = HIGH_SHELF_HEIGHT;

  public MainTeleop(Robot robot) {
    var controller = robot.controller;
    var swerve = robot.swerve;
    var elevator = robot.elevator;
    var roller = robot.roller;

    //sticks: left = drive, right = turn (flipped bc up/left is negative)
    swerve.setDefaultCommand(
        swerve.joystickDrive(
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX()));

    //options: way the robot faces now = forward
    controller.options().onTrue(swerve.resetHeading());

    //d-pad: elevator heights on press
    controller.dpadDown().onTrue(elevator.goHome());
    controller.dpadLeft().onTrue(elevator.goToHumanIntake());
    controller.dpadRight().onTrue(elevator.goToLowShelf());
    controller.dpadUp().onTrue(elevator.goToHighShelf());

    //d-pad right/upremembers which shelf it scored on
    controller.dpadRight().onTrue(selectShelf(LOW_SHELF_HEIGHT, "SelectLowShelf"));
    controller.dpadUp().onTrue(selectShelf(HIGH_SHELF_HEIGHT, "SelectHighShelf"));

    //-triggers hold fo rint ake/outtake
    controller.R2().whileTrue(roller.intake());
    controller.L2().whileTrue(roller.outtake());

    // bumpers: goes to theight then rolls (stops when button no longer held)
    //L1: elevator to human intake height, then intake
    controller.L1().whileTrue(ScoringCommands.fullIntake(elevator, roller));
    //R1: elevator to the selected shelf, then spit the game piece out
    controller.R1().whileTrue(
        ScoringCommands.fullScore(elevator, roller, () -> selectedShelfHeight));
  }

  // saves which shelf was picked
  private Command selectShelf(double height, String name) {
    return Command.noRequirements(coroutine -> selectedShelfHeight = height).named(name);
  }
}