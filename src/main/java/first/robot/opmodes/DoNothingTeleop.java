package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

// does nothing: no buttons, nothing is sent to any motor
// for testing (ex: phoenix tuner can control motors while enabled without the code fighting it)
@Teleop(name = "Do Nothing")
public class DoNothingTeleop implements OpMode {

    public DoNothingTeleop(Robot robot) {
        // swap every default command for an idle one that sends nothing
        robot.drive.useIdle();
        robot.superstructure.useIdle();
    }
}
