package first.robot.opmodes;

import static first.robot.constants.AutoConstants.*;

import first.robot.Robot;
import first.robot.mechanisms.Superstructure;
import first.robot.mechanisms.drive.Drive;
import org.wpilib.command3.Command;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

// same as Main Teleop, but holding L1/R1 also drives the robot there for you
@Teleop(name = "Assisted Teleop")
public class AssistedTeleop implements OpMode {

    // which shelf R1 goes to (changes when you press d-pad right or up)
    private boolean lowShelfSelected = false;

    public AssistedTeleop(Robot robot) {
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

        // d-pad right/up remembers which shelf R1 goes to
        controller.dpadRight().onTrue(selectShelf(true, "SelectLowShelf"));
        controller.dpadUp().onTrue(selectShelf(false, "SelectHighShelf"));

        // triggers: hold for intake/outtake
        controller.L2().whileTrue(superstructure.intake());
        controller.R2().whileTrue(superstructure.outtake());

        // bumpers: auto drive + elevator at the same time, then rollers (let go = you drive again)
        // L1: drive to human station + intake height, then intake
        controller.L1().whileTrue(autoDriveIntake(swerve, superstructure));
        // R1: drive to the selected shelf + shelf height, then outtake
        controller.R1().whileTrue(autoDriveScore(swerve, superstructure));
    }

    // drives to the human station WHILE raising the elevator, then intakes until cancelled
    private Command autoDriveIntake(Drive swerve, Superstructure superstructure) {
        // noRequirements = this command doesnt own a mechanism itself, the commands inside do
        return Command.noRequirements(coroutine -> {
            // awaitAll = do both at the same time, wait for both to finish
            coroutine.awaitAll(
                swerve.driveToPose(() -> HUMAN_STATION_POSE, "DriveToHumanStation"),
                superstructure.goToHumanIntake());
            coroutine.await(superstructure.intake());
        })
            .named("AutoDriveIntake");
    }

    // drives to the selected shelf WHILE raising the elevator, then outtakes until cancelled
    private Command autoDriveScore(Drive swerve, Superstructure superstructure) {
        return Command.noRequirements(coroutine -> {
            coroutine.awaitAll(
                swerve.driveToPose(
                    () -> lowShelfSelected ? LOW_SHELF_POSE : HIGH_SHELF_POSE, "DriveToShelf"),
                lowShelfSelected ? superstructure.goToLowShelf() : superstructure.goToHighShelf());
            coroutine.await(superstructure.outtake());
        })
            .named("AutoDriveScore");
    }

    // saves which shelf was picked
    private Command selectShelf(boolean low, String name) {
        return Command.noRequirements(coroutine -> lowShelfSelected = low).named(name);
    }
}
