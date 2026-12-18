package first.robot.mechanisms.roller;

import static first.robot.constants.RollerConstants.*;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

// end effector: two rollers that intake and spit out the game piece
// uses the IO layer so the same code works on the real robot, in sim, and in log replay
public class RollerSubsystem implements Mechanism {
    private final RollerIO io;
    private final RollerIOInputsAutoLogged inputs = new RollerIOInputsAutoLogged();

    public RollerSubsystem(RollerIO io) {
        this.io = io;

        // commands v3 mechanisms dont have periodic(), so we ask the scheduler to run it every loop
        Scheduler.getDefault().addPeriodic(this::periodic);

        // when nothing else is using the rollers, keep them stopped
        setDefaultCommand(stop());
    }

    // runs every 20ms: read sensors and log everything
    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Roller", inputs);
    }

    // spins both rollers inward until cancelled (ex: button released)
    public Command intake() {
        return run(coroutine -> {
            io.setVoltage(INTAKE_VOLTAGE);
            coroutine.park(); // keep running until something cancels this
        })
            .named("Roller.Intake");
    }

    // spins both rollers outward to spit the game piece out, until cancelled
    public Command outtake() {
        return run(coroutine -> {
            io.setVoltage(OUTTAKE_VOLTAGE);
            coroutine.park();
        })
            .named("Roller.Outtake");
    }

    // DO NOTHING: sends nothing at all to the motors (for testing / phoenix tuner)
    public Command doNothing() {
        return run(coroutine -> coroutine.park()).named("Roller.DoNothing");
    }

    public void useIdle() {
        setDefaultCommand(doNothing());
    }

    // default command: rollers off
    public Command stop() {
        return runRepeatedly(io::stop).named("Roller.Stop");
    }
}
