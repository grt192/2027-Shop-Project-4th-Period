package first.robot.mechanisms;

import first.robot.mechanisms.elevator.ElevatorIO;
import first.robot.mechanisms.elevator.ElevatorSubsystem;
import first.robot.mechanisms.roller.RollerIO;
import first.robot.mechanisms.roller.RollerSubsystem;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

// superstructure: the elevator + the rollers, used together
// the elevator and rollers are private, so the only way to control them is through these commands
// (same idea as Intake = IntakeWrist + IntakeRoller in the wpilib rebuiltcmdv3 example)
//
// the elevator and rollers keep their own default commands (hold height / rollers off),
// so whichever part a superstructure command isnt using right now stays safe
public class Superstructure implements Mechanism {
    private final ElevatorSubsystem elevator;
    private final RollerSubsystem roller;

    // takes the IO layers so Robot can still pick real / sim / replay hardware
    public Superstructure(ElevatorIO elevatorIO, RollerIO rollerIO) {
        elevator = new ElevatorSubsystem(elevatorIO);
        roller = new RollerSubsystem(rollerIO);
    }

    // ---------------- elevator heights (finish once at the height) ----------------
    public Command goHome() {
        return run(coroutine -> coroutine.await(elevator.goHome())).named("Superstructure.GoHome");
    }

    public Command goToHumanIntake() {
        return run(coroutine -> coroutine.await(elevator.goToHumanIntake()))
            .named("Superstructure.HumanIntake");
    }

    public Command goToLowShelf() {
        return run(coroutine -> coroutine.await(elevator.goToLowShelf()))
            .named("Superstructure.LowShelf");
    }

    public Command goToHighShelf() {
        return run(coroutine -> coroutine.await(elevator.goToHighShelf()))
            .named("Superstructure.HighShelf");
    }

    // ---------------- manual rollers (run until cancelled) ----------------
    public Command intake() {
        return run(coroutine -> coroutine.await(roller.intake())).named("Superstructure.Intake");
    }

    public Command outtake() {
        return run(coroutine -> coroutine.await(roller.outtake())).named("Superstructure.Outtake");
    }

    // ---------------- manual elevator (manual teleop, no PID) ----------------
    // noRequirements = doesnt lock the whole superstructure,
    // so you can move the elevator AND run the rollers at the same time
    public Command elevatorUp() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.manualUp()))
            .named("Superstructure.ElevatorUp");
    }

    public Command elevatorDown() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.manualDown()))
            .named("Superstructure.ElevatorDown");
    }

    // ---------------- rotation PID elevator (both manual teleops, all in ROTATIONS) ----------------
    // noRequirements again so the elevator and rollers can run at the same time
    public Command elevatorJogUp() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.jogUp()))
            .named("Superstructure.ElevatorJogUp");
    }

    public Command elevatorJogDown() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.jogDown()))
            .named("Superstructure.ElevatorJogDown");
    }

    // triangle in both manual teleops: HIGH_SHELF_ROTATIONS, keeps holding until R1/R2 is pressed
    public Command elevatorToHighShelfRotations() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.toHighShelfRotations()))
            .named("Superstructure.ElevatorToHighShelfRotations");
    }

    // cross in both manual teleops: ZERO_ROTATIONS, keeps holding until R1/R2 is pressed
    public Command elevatorToZeroRotations() {
        return Command.noRequirements(coroutine -> coroutine.await(elevator.toZeroRotations()))
            .named("Superstructure.ElevatorToZeroRotations");
    }

    // when no button is held, the PID holds the target rotations
    // call this in the PID manual teleop's constructor (only lasts while that opmode is running)
    public void usePIDElevator() {
        elevator.useRotationHold();
    }

    // do nothing opmode: elevator + rollers get no commands at all
    public void useIdle() {
        elevator.useIdle();
        roller.useIdle();
    }

    // when no button is held, the elevator uses the manual hold instead of the PID hold
    // call this in the manual teleop's constructor (only lasts while that opmode is running)
    public void useManualElevator() {
        elevator.useManualHold();
    }

    // ---------------- combined commands ----------------
    // full intake: go to human intake height, THEN run the rollers inward until cancelled
    public Command fullIntake() {
        return run(coroutine -> {
            coroutine.await(elevator.goToHumanIntake()); // wait until at intake height
            coroutine.await(roller.intake()); // then intake (runs until the button is released)
        })
            .named("Superstructure.FullIntake");
    }

    // full score: go to the chosen shelf height, THEN spit the game piece out until cancelled
    // shelfHeight is a supplier so the teleop can change which shelf is picked
    public Command fullScore(DoubleSupplier shelfHeight) {
        return run(coroutine -> {
            coroutine.await(elevator.moveTo(shelfHeight.getAsDouble(), "Elevator.ScoreHeight"));
            coroutine.await(roller.outtake());
        })
            .named("Superstructure.FullScore");
    }
}
