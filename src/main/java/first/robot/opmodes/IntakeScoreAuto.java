package first.robot.opmodes;

import static first.robot.constants.AutoConstants.*;
import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import first.robot.mechanisms.drive.Drive;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

@Autonomous(name = "Intake + Score")
public class IntakeScoreAuto implements OpMode {
    // true once the robot is enabled
    private final Trigger enabled = new Trigger(RobotState::isEnabled);

    public IntakeScoreAuto(Robot robot) {
        // starts the routine when auto is enabled
        enabled.onTrue(intakeAndScore(robot));
    }

    // start -> human station -> intake -> high shelf -> score -> elevator home
    private Command intakeAndScore(Robot robot) {
        var swerve = robot.drive;
        var superstructure = robot.superstructure; // elevator + rollers

        return Command.noRequirements(coroutine -> {
            // tell odometry where the robot starts (flipped to our side on red)
            swerve.setPose(Drive.flipForAlliance(START_POSE));

            // drive to human station while raising the elevator
            coroutine.awaitAll(
                swerve.driveToPose(() -> HUMAN_STATION_POSE, "Auto.ToHumanStation"),
                superstructure.goToHumanIntake());

            // intake for a set time
            coroutine.await(superstructure.intake().withTimeout(Seconds.of(AUTO_INTAKE_SECONDS)));

            // drive to high shelf while raising the elevator
            coroutine.awaitAll(
                swerve.driveToPose(() -> HIGH_SHELF_POSE, "Auto.ToHighShelf"),
                superstructure.goToHighShelf());

            // outtake for a set time
            coroutine.await(superstructure.outtake().withTimeout(Seconds.of(AUTO_OUTTAKE_SECONDS)));

            // elevator back down
            coroutine.await(superstructure.goHome());
        })
            .named("Auto.IntakeScore");
    }
}
