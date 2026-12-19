package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

// same as manual teleop, but the elevator always uses the PID (all in ROTATIONS)
// no odometry, no vision, no apriltags
//
// CONTROLS (PS5):
// left stick = drive (field relative, gyro only)
// right stick = turn (left/right)
// options = way the robot faces now = forward
// L1 (hold) = rollers intake
// L2 (hold) = rollers outtake
// R1 (hold) = PID target moves up (JOG_ROTATIONS_PER_SEC), elevator follows
// R2 (hold) = PID target moves down
// let go of R1/R2 = PID holds right there
// triangle = elevator to HIGH_SHELF_ROTATIONS (32), keeps holding until R1/R2 is pressed
// cross = elevator to ZERO_ROTATIONS (0), keeps holding until R1/R2 is pressed
// target never goes past MIN_ROTATIONS / MAX_ROTATIONS (soft limits)
@Teleop(name = "PID Manual Teleop")
public class PIDManualTeleop implements OpMode {

    public PIDManualTeleop(Robot robot) {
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

        // elevator: no button held = PID holds the target rotations
        superstructure.usePIDElevator();

        // rollers: hold to run, let go to stop
        controller.L1().whileTrue(superstructure.intake());
        controller.L2().whileTrue(superstructure.outtake());

        // elevator: hold to move the PID target up/down
        controller.R1().whileTrue(superstructure.elevatorJogUp());
        controller.R2().whileTrue(superstructure.elevatorJogDown());

        // elevator presets (rotations), press once
        controller.triangle().onTrue(superstructure.elevatorToHighShelfRotations());
        controller.cross().onTrue(superstructure.elevatorToZeroRotations());
        // press to high/low
    }
}
