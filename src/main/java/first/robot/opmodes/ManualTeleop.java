package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

// manual teleop: everything is driver controlled
// no odometry, no vision, no apriltags
// elevator PID is only used by the triangle/cross presets (in ROTATIONS)
//
// CONTROLS (PS5):
// left stick = drive (field relative, gyro only)
// right stick = turn (left/right)
// options = way the robot faces now = forward
// L1 (hold) = rollers intake
// L2 (hold) = rollers outtake
// R1 (hold) = elevator up (slow)
// R2 (hold) = elevator down (slow)
// let go of R1/R2 = elevator holds where it is (brake mode), soft limits stop it at top/bottom
// triangle = elevator to HIGH_SHELF_ROTATIONS (32), PID keeps holding until R1/R2 is pressed
// cross = elevator to ZERO_ROTATIONS (0), PID keeps holding until R1/R2 is pressed
@Teleop(name = "Manual Teleop")
public class ManualTeleop implements OpMode {

    public ManualTeleop(Robot robot) {
        var controller = robot.controller;
        var swerve = robot.drive;
        var superstructure = robot.superstructure; // elevator + rollers

        // sticks: left = drive, right = turn (flipped bc up/left is negative)
        // gyro only: forward = way the robot faced at startup or when options was pressed
        swerve.setDefaultCommand(
            swerve.gyroJoystickDrive(
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> -controller.getRightX()));

        // options: way the robot faces now = forward
        controller.options().onTrue(swerve.resetGyroHeadingCommand());

        // elevator: no button held = manual hold (not the PID hold)
        superstructure.useManualElevator();

        // bumpers/triggers, all hold to run, let go to stop
        controller.L1().whileTrue(superstructure.intake());
        controller.L2().whileTrue(superstructure.outtake());
        controller.R1().whileTrue(superstructure.elevatorUp());
        controller.R2().whileTrue(superstructure.elevatorDown());

        // elevator presets (PID, rotations), press once
        controller.triangle().onTrue(superstructure.elevatorToHighShelfRotations());
        controller.cross().onTrue(superstructure.elevatorToZeroRotations());
    }
}
