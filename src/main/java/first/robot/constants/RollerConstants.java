package first.robot.constants;

import com.ctre.phoenix6.signals.InvertedValue;


public final class RollerConstants {
    private RollerConstants() {}

    // CAN:
    // CAN IDs (the CAN bus itself is made in Robot.java)
    public static final int TOP_ROLLER_ID = 15;
    public static final int BOTTOM_ROLLER_ID = 16;

    // MOTOR DIRECTION
    // INTAKE_VOLTAGE pulls the game piece IN
    // rollers face same way
    public static final InvertedValue TOP_ROLLER_INVERTED = InvertedValue.CounterClockwise_Positive;
    public static final InvertedValue BOTTOM_ROLLER_INVERTED =
        InvertedValue.CounterClockwise_Positive;

    // speeds (in volts -12 to 12)
    // tune on robot
    public static final double INTAKE_VOLTAGE = 12.0;
    public static final double OUTTAKE_VOLTAGE = -12.0; // negative = balls out

    // SAFETY LIMITS
    public static final double STATOR_CURRENT_LIMIT_AMPS = 30.0; // effects output of motor (torque)

    // SIM ONLY:
    // motor rotations per roller rotation
    public static final double SIM_GEAR_RATIO = 3.0; // TBD ask Julius (end effector gear ratio, assembly changed and its new)
    // how hard the roller is to spin up (kg*m^2), small number for a light roller (dk why itss kg*m^2)
    public static final double SIM_MOI = 0.001;
}
