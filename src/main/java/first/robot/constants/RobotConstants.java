package first.robot.constants;

import org.wpilib.hardware.bus.CANPort;

// robot-wide settings: which CAN bus everything is on + on/off switches
// change these here, nowhere else
public final class RobotConstants {
    private RobotConstants() {}

    // CAN BUSES:
    // systemcore CAN ports are CAN_S0 to CAN_S4
    // elevator + rollers
    public static final CANPort MECH_CAN_PORT = CANPort.CAN_S1;
    // all 4 swerve modules (drive motors, steer motors, CANcoders)
    public static final CANPort SWERVE_CAN_PORT = CANPort.CAN_S0;
    // pigeon gyro (change if its on a different port than swerve)
    public static final CANPort GYRO_CAN_PORT = CANPort.CAN_S0;

    // ON/OFF SWITCHES (real robot only, sim always runs everything):
    // false = swerve motors + pigeon arent used at all (no CAN messages to them)
    // teleops still run fine, the sticks just dont drive anything
    public static final boolean SWERVE_ENABLED = true;
}
