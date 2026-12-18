package first.robot.mechanisms.elevator;

import static first.robot.constants.ElevatorConstants.*;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.RobotState;

// elevator carriage: moves the end effector between 4 preset heights
// this is the ONLY place that deals in height (meters), the IO layer is all motor rotations
// uses the IO layer so the same code works on the real robot, in sim, and in log replay
//
// zeroing: the encoder = 0 when the code starts (elevator has to be all the way down)
// the CANrange (TOF) is only used to double check that on every enable, it never changes the zero
public class ElevatorSubsystem implements Mechanism {
    private final ElevatorIO io;
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

    private double targetHeight = HOME_HEIGHT; // where the elevator is trying to go (meters)
    private boolean wasEnabled = false; // to catch the moment the robot gets enabled
    private boolean zeroCheckOK = true; // false if the encoder and CANrange disagreed on enable
    private double targetRotations = ZERO_ROTATIONS; // PID manual teleop target (rotations, no meters)

    private static final double LOOP_PERIOD_SECS = 0.02;

    public ElevatorSubsystem(ElevatorIO io) {
        this.io = io;

        // commands v3 mechanisms dont have periodic(), so we ask the scheduler to run it every loop
        Scheduler.getDefault().addPeriodic(this::periodic);

        // when nothing else is using the elevator, keep holding the last target height
        setDefaultCommand(holdTarget());
    }

    // HEIGHT <-> ROTATIONS:
    // meters of height to motor rotations
    private static double heightToRotations(double heightMeters) {
        return heightMeters * MOTOR_ROTATIONS_PER_METER;
    }

    // motor rotations to meters of height
    private static double rotationsToHeight(double rotations) {
        return rotations / MOTOR_ROTATIONS_PER_METER;
    }

    // keeps a height inside the soft limits, so a target past them is never asked for
    private static double clampHeight(double heightMeters) {
        return Math.clamp(
            heightMeters, rotationsToHeight(MIN_ROTATIONS), rotationsToHeight(MAX_ROTATIONS));
    }

    // runs every 20ms: read sensors, check the zero on enable, log everything
    private void periodic() {
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        // the moment the robot gets enabled: does the CANrange agree with the encoder?
        boolean enabled = RobotState.isEnabled();
        if (enabled && !wasEnabled) {
            checkZero();
            // PID manual teleop starts holding wherever the elevator is right now (no jump)
            targetRotations = clampRotations(getRotations());
        }
        wasEnabled = enabled;

        Logger.recordOutput("Elevator/HeightMeters", getHeight());
        Logger.recordOutput("Elevator/TargetHeight", targetHeight);
        Logger.recordOutput("Elevator/TargetRotations", heightToRotations(targetHeight));
        Logger.recordOutput("Elevator/CanrangeHeightMeters", getCanrangeHeight());
        // encoder height minus CANrange height (should stay close to 0)
        Logger.recordOutput("Elevator/EncoderMinusCanrangeMeters", getHeight() - getCanrangeHeight());
        Logger.recordOutput("Elevator/AtTarget", atTarget());
        Logger.recordOutput("Elevator/ZeroCheckOK", zeroCheckOK);
        Logger.recordOutput("Elevator/PIDTargetRotations", targetRotations);
        Logger.recordOutput("Elevator/AtPIDTargetRotations", atTargetRotations());
    }

    // compares encoder height to CANrange height, warns on the driver station if theyre too far apart
    // (only a warning, the CANrange can be off sometimes so it doesnt change anything)
    private void checkZero() {
        if (!inputs.canrangeValid) {
            DriverStationErrors.reportWarning("Elevator: CANrange reading not valid, couldnt check zero", false);
            return;
        }
        double difference = Math.abs(getHeight() - getCanrangeHeight());
        zeroCheckOK = difference <= ZERO_CHECK_TOLERANCE_METERS;
        if (!zeroCheckOK) {
            DriverStationErrors.reportWarning(
                "TOF sensor detects that elevator height is not at home. Check if its properly at the bottom.",
                false);
        }
    }

    // current height in meters (from the motor encoder)
    public double getHeight() {
        return rotationsToHeight(inputs.positionRotations); // height
    }

    public double getRotations() {
        return inputs.positionRotations; // rotations
    }

    // height the CANrange sees (distance - distance at home)
    private double getCanrangeHeight() {
        return inputs.canrangeDistanceMeters - CANRANGE_HOME_DISTANCE;
    }

    // true when the elevator is within HEIGHT_TOLERANCE of the target
    public boolean atTarget() {
        return Math.abs(getHeight() - targetHeight) < HEIGHT_TOLERANCE;
    }

    // moves to a height and FINISHES once it gets there (the default command then keeps holding it)
    // heights past the soft limits get clamped to the limit
    public Command moveTo(double height, String name) {
        return run(coroutine -> {
            targetHeight = clampHeight(height);
            io.setTargetRotations(heightToRotations(targetHeight));
            coroutine.waitUntil(this::atTarget); // pause here until we reach the height
        })
            .named(name);
    }

    // the 4 preset heights
    public Command goHome() {
        return moveTo(HOME_HEIGHT, "Elevator.GoHome");
    }

    public Command goToHumanIntake() {
        return moveTo(HUMAN_INTAKE_HEIGHT, "Elevator.HumanIntake");
    }

    public Command goToLowShelf() {
        return moveTo(LOW_SHELF_HEIGHT, "Elevator.LowShelf");
    }

    public Command goToHighShelf() {
        return moveTo(HIGH_SHELF_HEIGHT, "Elevator.HighShelf");
    }

    // default command: keep sending the last target so the elevator stays put
    // (runRepeatedly = old v2 run(), runs every loop)
    public Command holdTarget() {
        return runRepeatedly(() -> io.setTargetRotations(heightToRotations(targetHeight)))
            .named("Elevator.HoldTarget");
    }

    // MANUAL CONTROL (manual teleop, no PID = no tuning):
    // hold a button = fixed voltage, let go = hold voltage + brake mode
    // the soft limits still stop it at the top/bottom

    // runs the motors at a set voltage while held
    // targetHeight follows the elevator so the PID hold doesnt jump if you switch opmodes later
    public Command manualMove(double volts, String name) {
        return runRepeatedly(() -> {
            io.setVoltage(volts);
            targetHeight = getHeight();
        })
            .named(name);
    }

    public Command manualUp() {
        return manualMove(MANUAL_UP_VOLTS, "Elevator.ManualUp");
    }

    public Command manualDown() {
        return manualMove(MANUAL_DOWN_VOLTS, "Elevator.ManualDown");
    }

    // what the elevator does when no button is held (manual teleop)
    public Command manualHold() {
        return manualMove(MANUAL_HOLD_VOLTS, "Elevator.ManualHold");
    }

    // ROTATION PID (manual teleop presets + PID manual teleop, everything in ROTATIONS, no meters):
    // keeps a target inside the soft limits
    private static double clampRotations(double rotations) {
        return Math.clamp(rotations, MIN_ROTATIONS, MAX_ROTATIONS);
    }

    // true when the elevator is within ROTATION_TOLERANCE of the PID target
    public boolean atTargetRotations() {
        return Math.abs(getRotations() - targetRotations) < ROTATION_TOLERANCE;
    }

    // default in the PID manual teleop: PID holds the target rotations
    public Command holdRotations() {
        return runRepeatedly(() -> io.setTargetRotations(targetRotations))
            .named("Elevator.HoldRotations");
    }

    // R1/R2: moves the PID target up/down at a set speed while held, the PID follows it
    // let go = holdRotations keeps it right there
    public Command jog(double rotationsPerSec, String name) {
        return runRepeatedly(() -> {
            targetRotations = clampRotations(targetRotations + rotationsPerSec * LOOP_PERIOD_SECS);
            io.setTargetRotations(targetRotations);
        })
            .named(name);
    }

    public Command jogUp() {
        return jog(JOG_ROTATIONS_PER_SEC, "Elevator.JogUp");
    }

    public Command jogDown() {
        return jog(-JOG_ROTATIONS_PER_SEC, "Elevator.JogDown");
    }

    // goes to a target in rotations and KEEPS holding it (never finishes on its own)
    // R1/R2 cancel it bc they also use the elevator
    public Command moveToRotations(double rotations, String name) {
        return runRepeatedly(() -> {
            targetRotations = clampRotations(rotations);
            io.setTargetRotations(targetRotations);
        })
            .named(name);
    }

    public Command toHighShelfRotations() {
        return moveToRotations(HIGH_SHELF_ROTATIONS, "Elevator.HighShelfRotations");
    }

    public Command toZeroRotations() {
        return moveToRotations(ZERO_ROTATIONS, "Elevator.ZeroRotations");
    }

    // swaps the default for the rotation PID hold (only while the opmode that calls this is running)
    public void useRotationHold() {
        setDefaultCommand(holdRotations());
    }

    // DO NOTHING: sends nothing at all to the motors (for testing / phoenix tuner)
    public Command doNothing() {
        return run(coroutine -> coroutine.park()).named("Elevator.DoNothing");
    }

    public void useIdle() {
        setDefaultCommand(doNothing());
    }

    // swaps the PID hold default for the manual hold (only while the opmode that calls this is running)
    public void useManualHold() {
        setDefaultCommand(manualHold());
    }

    // stops the motors completely (for testing)
    public Command stop() {
        return runRepeatedly(io::stop).named("Elevator.Stop");
    }
}
