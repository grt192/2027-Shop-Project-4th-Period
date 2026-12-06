package first.robot.mechanisms.elevator;

import static first.robot.constants.ElevatorConstants.*;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;

//elevator: moves the end effector between 4 preset heights
//uses the IO layer so the same code works on the real robot, in sim, and in log replay
public class ElevatorSubsystem implements Mechanism {
  private final ElevatorIO io;
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();

  private double targetHeight = HOME_HEIGHT; //where the elevator is trying to go
  private boolean zeroedWithCanrange = false; //true once the CANrange has set the encoder

  public ElevatorSubsystem(ElevatorIO io) {
    this.io = io;

    //commands v3 mechanisms dont have periodic(), so we ask the scheduler to run it every loop
    Scheduler.getDefault().addPeriodic(this::periodic);

    //when nothing else is using the elevator, keep holding the last target height
    setDefaultCommand(holdTarget());
  }

  //runs every 20ms: read sensors, log everything, zero with the CANrange once
  private void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    //first good CANrange reading = tell the encoder the real height
    //(so the elevator doesnt HAVE to start at the bottom anymore)
    if (!zeroedWithCanrange && inputs.canrangeValid) {
      io.resetHeight(inputs.canrangeHeightMeters);
      zeroedWithCanrange = true;
    }

    Logger.recordOutput("Elevator/TargetHeight", targetHeight);
    Logger.recordOutput("Elevator/AtTarget", atTarget());
    Logger.recordOutput("Elevator/ZeroedWithCanrange", zeroedWithCanrange);
  }

  //current height in meters (from the encoder)
  public double getHeight() {
    return inputs.heightMeters;
  }

  //true when the elevator is within HEIGHT_TOLERANCE of the target
  public boolean atTarget() {
    return Math.abs(inputs.heightMeters - targetHeight) < HEIGHT_TOLERANCE;
  }

  //moves to a height and FINISHES once it gets there (the default command then keeps holding it)
  public Command moveTo(double height, String name) {
    return run(coroutine -> {
          targetHeight = height;
          io.setTargetHeight(height);
          coroutine.waitUntil(this::atTarget); //pause here until we reach the height
        })
        .named(name);
  }

  //the 4 preset heights
  public Command goHome() {
    return run(coroutine -> {
          targetHeight = HOME_HEIGHT;
          io.setTargetHeight(HOME_HEIGHT);
          coroutine.waitUntil(this::atTarget);
          //at the bottom = good time to re-sync the encoder with the CANrange
          if (inputs.canrangeValid) {
            io.resetHeight(inputs.canrangeHeightMeters);
          }
        })
        .named("Elevator.GoHome");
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

  //default command: keep sending the last target so the elevator stays put
  //(runRepeatedly = old v2 run(), runs every loop)
  public Command holdTarget() {
    return runRepeatedly(() -> io.setTargetHeight(targetHeight)).named("Elevator.HoldTarget");
  }

  //stops the motors completely (for testing)
  public Command stop() {
    return runRepeatedly(io::stop).named("Elevator.Stop");
  }
}