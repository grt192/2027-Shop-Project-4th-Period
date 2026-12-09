package first.robot.opmodes;

import static first.robot.constants.AutoConstants.*;
import static org.wpilib.units.Units.Seconds;

import com.pathplanner.lib.path.PathPlannerPath;
import first.robot.Robot;
import first.robot.mechanisms.Superstructure;
import first.robot.mechanisms.drive.Drive;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

// auton that uses tony's pathplanner paths (same order as shopProjAuton.auto in the app)
//
// ORDER:
// 0. odometry gets reset to the start of "Start To Intake" (robot has to be placed there)
// 1. Start To Intake elevator -> intake height while driving, then intake
// 2. Intake to Outtake 1 elevator -> high shelf while driving, then outtake
// 3. Outtake to Intake 1 elevator -> intake height while driving, then intake
// 4. Intake to Outtake 2 elevator -> high shelf while driving, then outtake
// 5. Outtake to Intake 2 elevator -> intake height while driving, then intake
//
// STOPS order/ what happens:
// after the last intake the auto is done: wheels stopped, rollers off,
// elevator stays at intake height so its ready for teleop
// if auto time runs out or the robot gets disabled first, everything is cancelled and the wheels stop
// if any path file doesnt load, the auto doesnt run at all (error shows on the driver station)
@Autonomous(name = "Shop Proj Auton")
public class ShopProjAuton implements OpMode {
    // tony's paths, loaded once when this auto is picked
    // (names = file names in src/main/deploy/pathplanner/paths/ without .path)
    private final PathPlannerPath startToIntake = Drive.loadPath("Start To Intake");
    private final PathPlannerPath intakeToOuttake1 = Drive.loadPath("Intake to Outtake 1");
    private final PathPlannerPath outtakeToIntake1 = Drive.loadPath("Outtake to Intake 1");
    private final PathPlannerPath intakeToOuttake2 = Drive.loadPath("Intake to Outtake 2");
    private final PathPlannerPath outtakeToIntake2 = Drive.loadPath("Outtake to Intake 2");

    // true once the robot is enabled
    private final Trigger enabled = new Trigger(RobotState::isEnabled);

    public ShopProjAuton(Robot robot) {
        // starts the routine when auto is enabled
        enabled.onTrue(runAuto(robot.drive, robot.superstructure));
    }

    // the whole auto, step by step (see the order at the top)
    private Command runAuto(Drive swerve, Superstructure superstructure) {
        return Command.noRequirements(coroutine -> {
            // a missing path = dont drive blind, skip the auto
            if (!allPathsLoaded()) {
                DriverStationErrors.reportError("Shop Proj Auton skipped: a path file didnt load", false);
                return;
            }

            // 0. tell odometry where the robot starts
            swerve.resetToPathStart(startToIntake);

            // 1-5. tony's paths in order
            coroutine.await(intakeLeg(swerve, superstructure, startToIntake, "Auto.StartToIntake"));
            coroutine.await(scoreLeg(swerve, superstructure, intakeToOuttake1, "Auto.IntakeToOuttake1"));
            coroutine.await(intakeLeg(swerve, superstructure, outtakeToIntake1, "Auto.OuttakeToIntake1"));
            coroutine.await(scoreLeg(swerve, superstructure, intakeToOuttake2, "Auto.IntakeToOuttake2"));
            coroutine.await(intakeLeg(swerve, superstructure, outtakeToIntake2, "Auto.OuttakeToIntake2"));
        })
            .named("Auto.ShopProjAuton");
    }

    // drive a path to the human station while the elevator goes to intake height, then intake
    // (tony's "elevatorToIntake" marker is at the start of the path, so it runs the whole time)
    private Command intakeLeg(
        Drive swerve, Superstructure superstructure, PathPlannerPath path, String name) {
        return Command.noRequirements(coroutine -> {
            // awaitAll = drive and move the elevator at the same time, wait for both
            coroutine.awaitAll(swerve.followPath(path, name), superstructure.goToHumanIntake());
            coroutine.await(superstructure.intake().withTimeout(Seconds.of(AUTO_INTAKE_SECONDS)));
        })
            .named(name + ".Leg");
    }

    // drive a path to the shelf while the elevator goes to the high shelf, then outtake
    // (tony's "elevatorToOuttake" marker is at the start of the path, so it runs the whole time)
    private Command scoreLeg(
        Drive swerve, Superstructure superstructure, PathPlannerPath path, String name) {
        return Command.noRequirements(coroutine -> {
            coroutine.awaitAll(swerve.followPath(path, name), superstructure.goToHighShelf());
            coroutine.await(superstructure.outtake().withTimeout(Seconds.of(AUTO_OUTTAKE_SECONDS)));
        })
            .named(name + ".Leg");
    }

    // true if all 5 path files loaded
    private boolean allPathsLoaded() {
        return startToIntake != null
            && intakeToOuttake1 != null
            && outtakeToIntake1 != null
            && intakeToOuttake2 != null
            && outtakeToIntake2 != null;
    }
}
