package first.robot.opmodes;

import static first.robot.constants.AutoConstants.*;
import static first.robot.constants.ElevatorConstants.*;

import first.robot.Robot;
import first.robot.commands.ScoringCommands;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

//same as Main Teleop, but holding L1/R1 also drives the robot there for you
@Teleop(name = "Assisted Teleop")
public class AssistedTeleop implements OpMode {

  //which shelf R1 goes to (changes when you press d-pad right or up)
  private boolean lowShelfSelected = false;

  public AssistedTeleop(Robot robot) {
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

    //d-pad right/up remembers which shelf R1 goes to
    controller.dpadRight().onTrue(selectShelf(true, "SelectLowShelf"));
    controller.dpadUp().onTrue(selectShelf(false, "SelectHighShelf"));

    //triggers: hold for intake/outtake
    controller.R2().whileTrue(roller.intake());
    controller.L2().whileTrue(roller.outtake());

    //bumpers: auto drive + elevator at the same time, then rollers (let go = you drive again)
    //L1: drive to human station + intake height, then intake
    controller.L1().whileTrue(ScoringCommands.autoDriveIntake(swerve, elevator, roller));
    //R1: drive to the selected shelf + shelf height, then outtake
    controller.R1().whileTrue(
        ScoringCommands.autoDriveScore(
            swerve,
            elevator,
            roller,
            () -> lowShelfSelected ? LOW_SHELF_POSE : HIGH_SHELF_POSE,
            () -> lowShelfSelected ? LOW_SHELF_HEIGHT : HIGH_SHELF_HEIGHT));
  }

  //saves which shelf was picked
  private Command selectShelf(boolean low, String name) {
    return Command.noRequirements(coroutine -> lowShelfSelected = low).named(name);
  }
}