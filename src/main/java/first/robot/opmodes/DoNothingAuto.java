package first.robot.opmodes;

import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * An autonomous OpMode that does nothing. It's here so there is something to pick in the Driver
 * Station's autonomous dropdown. Every mechanism just runs its default (stop) command.
 */
@Autonomous(name = "Do Nothing")
public class DoNothingAuto implements OpMode {
  public DoNothingAuto() {}
}
