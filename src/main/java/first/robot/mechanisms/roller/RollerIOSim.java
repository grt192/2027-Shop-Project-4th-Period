package first.robot.mechanisms.roller;

import static first.robot.constants.RollerConstants.*;

import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.FlywheelSim;

// simulated rollers: wpilib physics sim instead of real motors
public class RollerIOSim implements RollerIO {
    private static final double LOOP_PERIOD_SECS = 0.02;

    // one kraken x60 per roller
    private final DCMotor motor = DCMotor.getKrakenX60(1);
    private final FlywheelSim topSim =
        new FlywheelSim(Models.flywheelFromPhysicalConstants(motor, SIM_MOI, SIM_GEAR_RATIO), motor);
    private final FlywheelSim bottomSim =
        new FlywheelSim(Models.flywheelFromPhysicalConstants(motor, SIM_MOI, SIM_GEAR_RATIO), motor);

    private double appliedVolts = 0.0;

    @Override
    public void updateInputs(RollerIOInputs inputs) {
        // step the physics forward one loop
        topSim.setInputVoltage(appliedVolts);
        bottomSim.setInputVoltage(appliedVolts);
        topSim.update(LOOP_PERIOD_SECS);
        bottomSim.update(LOOP_PERIOD_SECS);

        // sim motors are always "connected"
        // sim motor stay
        inputs.topConnected = true;
        inputs.bottomConnected = true;

        // sim gives radians per second, divide by 2pi for rotations per second
        inputs.topVelocityRotPerSec = topSim.getAngularVelocity() / (2.0 * Math.PI);
        inputs.bottomVelocityRotPerSec = bottomSim.getAngularVelocity() / (2.0 * Math.PI);
        inputs.topAppliedVolts = appliedVolts;
        inputs.bottomAppliedVolts = appliedVolts;
        inputs.topCurrentAmps = Math.abs(topSim.getCurrentDraw());
        inputs.bottomCurrentAmps = Math.abs(bottomSim.getCurrentDraw());
    }

    @Override
    public void setVoltage(double volts) {
        appliedVolts = Math.clamp(volts, -12.0, 12.0);
    }

    @Override
    public void stop() {
        appliedVolts = 0.0;
    }
}
