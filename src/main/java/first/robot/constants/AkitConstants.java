package first.robot.constants;

import org.wpilib.framework.RobotBase;

// advantagekit run modes (real robot, simulation, or replaying a log file)
public final class AkitConstants {
    private AkitConstants() {}

    // what mode to use when NOT on the real robot: SIM = physics sim, REPLAY = replay a log file
    public static final Mode SIM_MODE = Mode.SIM;

    // real robot always uses REAL, otherwise uses SIM_MODE
    public static final Mode CURRENT_MODE = RobotBase.isReal() ? Mode.REAL : SIM_MODE;

    public static final boolean TUNING_MODE = true;

    public enum Mode {
        REAL, // running on the real robot
        SIM, // running the physics simulator on a laptop
        REPLAY // replaying a saved log file
    }
}
