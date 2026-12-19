package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;

public final class ElevatorConstants {
    private ElevatorConstants() {}

    // CAN:

    // CAN IDs (the CAN bus itself is made in Robot.java)
    public static final int LEADER_ID = 14;
    public static final int FOLLOWER_ID = 13;
    public static final int CANRANGE_ID = 17;


    // MOTOR DIRECTION
    // flip to Clocjwise_Positivie if postitive volt makes the elevator go down
    public static final InvertedValue LEADER_INVERTED = InvertedValue.CounterClockwise_Positive;


    // aligned = follower spins same way
    // or opposed
    public static final MotorAlignmentValue FOLLOWER_ALIGNMENT = MotorAlignmentValue.Aligned;

    // gearing (from CAD?)
    // motor rotations per drum/sprocket rotation (ex: 5.0 means a 5:1 gearbox)
    public static final double GEAR_RATIO = 6.0;

    // radius of the drum or sprocket that pulls the elevator up (in meters)
    public static final double DRUM_RADIUS_METERS = 0.0254;

    // motor rotations needed to move the elevator 1 meter (calculated, dont edit)
    // only the ElevatorSubsystem uses this to turn meters <-> rotations
    public static final double MOTOR_ROTATIONS_PER_METER =
        GEAR_RATIO / (2.0 * Math.PI * DRUM_RADIUS_METERS);


    // PRESET HEIGHTS (meters above home)
    public static final double HOME_HEIGHT = 0.0; // all the way down
    public static final double HUMAN_INTAKE_HEIGHT = 0.30;
    public static final double LOW_SHELF_HEIGHT = 0.45;
    public static final double HIGH_SHELF_HEIGHT = 0.90;

    // highest the elevator can physically go (meters)
    public static final double MAX_HEIGHT = 1.0;

    // height tolerance (meters)
    public static final double HEIGHT_TOLERANCE = 0.02;

    // SOFT LIMITS (motor rotations from the encoder, the motor wont drive past these)
    // encoder = 0 when the code starts, so the elevator HAS to be all the way down at startup
    // measure on the robot: move it by hand to the top/bottom and read Elevator/positionRotations
    public static final double MIN_ROTATIONS = 0.0; // bottom (home)
    public static final double MAX_ROTATIONS = 36.0; // top, a bit under MAX_HEIGHT (1m = ~37.6 rotations)

    // PID and gravity for tuning:
    // volts per motor rotation of error (the motors work in rotations now, not meters)
    public static final double KP = 0.7;
    public static final double KI = 0.0;
    public static final double KD = 0.003;
    // gravity (volts)
    public static final double KG = 0.0;

    // PID MANUAL TELEOP (everything in ROTATIONS, no meters):
    public static final double HIGH_SHELF_ROTATIONS = 32.0; // triangle, tested on robot
    public static final double ZERO_ROTATIONS = 0.0; // cross, all the way down
    // how fast R1/R2 move the PID target (rotations per second)
    public static final double JOG_ROTATIONS_PER_SEC = 10.0;
    // how close counts as "at the target" (rotations), only for logging
    public static final double ROTATION_TOLERANCE = 0.5;

    // MANUAL CONTROL (manual teleop, no PID):
    // volts while holding the button, raise/lower to go faster/slower
    public static final double MANUAL_UP_VOLTS = 2.0; // R1, slow up FOR MANUAL AN PID MANUAL TELEOP
    public static final double MANUAL_DOWN_VOLTS = -1.0; // R2, slow down (gravity helps going down)
    // volts when no button is held, 0 = just brake mode
    // if it slowly slides down on the robot, raise this a little (try 0.2-0.4)
    public static final double MANUAL_HOLD_VOLTS = 0.0;

    // SAFETY LIMITS:
    public static final double STATOR_CURRENT_LIMIT_AMPS = 40.0;
    // max voltage the elevator can use
    public static final double MAX_VOLTAGE = 6.0;

    // CANrange (for the time of flight sensor):
    // only used to CHECK the encoder (logged + warning), it never changes the zero

    // the distance the CANrange reads (meters) when the elevator is at home
    // elevator height = CANrange distance - this offset
    public static final double CANRANGE_HOME_DISTANCE = 0.05;
    // readings weaker than this are ignored (2000 is CTRE's example value)
    public static final double CANRANGE_MIN_SIGNAL_STRENGTH = 2000.0;

    // canrange FOR ZEROING AT TE START:
    // on enable: if encoder and CANrange heights are further apart than this (meters), warn
    public static final double ZERO_CHECK_TOLERANCE_METERS = 0.03;

    // FOR SIMULATION ONLY:
    // rough weight of everything the elevator lifts (kg)
    public static final double SIM_CARRIAGE_MASS_KG = 4.0;
    // sim PID (the sim doesnt use the talonfx PID, so it has its own), volts per motor rotation
    public static final double SIM_KP = 0.7;
    public static final double SIM_KD = 0.0;
}
