package first.robot.opmodes;

import static first.robot.constants.ElevatorConstants.*;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;


@Teleop(name = "Main Teleop")
public class MainTeleop implements OpMode {

    // which shelf R1 scores on (changes when you press d-pad right or up)
    private double selectedShelfHeight = HIGH_SHELF_HEIGHT;

    public MainTeleop(Robot robot) {
        var controller = robot.controller;
        var swerve = robot.drive;
        var superstructure = robot.superstructure; // elevator + rollers

        // sticks: left = drive, right = turn (flipped bc up/left is negative)
        swerve.setDefaultCommand(
            swerve.joystickDrive(
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> -controller.getRightX()));

        // options: way the robot faces now = forward
        controller.options().onTrue(swerve.resetDriverHeadingCommand());

        // d-pad: elevator heights on press
        controller.dpadDown().onTrue(superstructure.goHome());
        controller.dpadLeft().onTrue(superstructure.goToHumanIntake());
        controller.dpadRight().onTrue(superstructure.goToLowShelf());
        controller.dpadUp().onTrue(superstructure.goToHighShelf());

        // d-pad right/upremembers which shelf it scored on
        controller.dpadRight().onTrue(selectShelf(LOW_SHELF_HEIGHT, "SelectLowShelf"));
        controller.dpadUp().onTrue(selectShelf(HIGH_SHELF_HEIGHT, "SelectHighShelf"));

        // -triggers hold fo rint ake/outtake
        controller.R2().whileTrue(superstructure.intake());
        controller.L2().whileTrue(superstructure.outtake());

        // bumpers: goes to theight then rolls (stops when button no longer held)
        // L1: elevator to human intake height, then intake
        controller.L1().whileTrue(superstructure.fullIntake());
        // R1: elevator to the selected shelf, then spit the game piece out
        controller.R1().whileTrue(superstructure.fullScore(() -> selectedShelfHeight));
    }

    // saves which shelf was picked
    private Command selectShelf(double height, String name) {
        return Command.noRequirements(coroutine -> selectedShelfHeight = height).named(name);
    }
}
