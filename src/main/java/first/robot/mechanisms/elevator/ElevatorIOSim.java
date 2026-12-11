package first.robot.mechanisms.elevator;

import static first.robot.constants.ElevatorConstants.*;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.simulation.ElevatorSim;

// simulated elevator: wpilib physics sim instead of real motors
// lets us test the code on a laptop without the robot
// the physics sim works in meters inside, but this file gives/takes motor rotations like the real one
public class ElevatorIOSim implements ElevatorIO {
    private static final double LOOP_PERIOD_SECS = 0.02;

    // two kraken x60s, gravity on, starts at home
    private final DCMotor gearbox = DCMotor.getKrakenX60(2);
    private final ElevatorSim sim =
        new ElevatorSim(
            gearbox,
            GEAR_RATIO,
            SIM_CARRIAGE_MASS_KG,
            DRUM_RADIUS_METERS,
            HOME_HEIGHT,
            MAX_HEIGHT,
            true,
            HOME_HEIGHT);

    // the sim does the PID on the laptop (the real robot does it inside the talonfx), in motor rotations
    private final PIDController pid = new PIDController(SIM_KP, 0.0, SIM_KD);

    // volts needed to hold the sim elevator up against gravity (calculated from physics)
    private final double simKG =
        gearbox.getVoltage(SIM_CARRIAGE_MASS_KG * 9.81 * DRUM_RADIUS_METERS / GEAR_RATIO, 0.0);

    private boolean closedLoop = false;
    private double openLoopVolts = 0.0; // manual voltage (when not using PID)
    private double targetRotations = 0.0;
    private double appliedVolts = 0.0;
    private double encoderOffsetRotations = 0.0; // lets resetRotations() work like the real encoder

    // true motor rotations from the sim's height
    private double simMotorRotations() {
        return sim.getPosition() * MOTOR_ROTATIONS_PER_METER;
    }

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
        // work out the voltage, then step the physics forward one loop
        if (closedLoop) {
            appliedVolts = pid.calculate(simMotorRotations(), targetRotations) + simKG;
        } else {
            // manual voltage, plus the gravity volts so the sim acts like brake mode holding it
            // (the sim doesnt simulate brake mode, without this it would just fall)
            appliedVolts = openLoopVolts + simKG;
        }
        appliedVolts = Math.clamp(appliedVolts, -MAX_VOLTAGE, MAX_VOLTAGE);

        // fake soft limits (same as the talonfx): no pushing up past the top or down past the bottom
        double encoderRotations = simMotorRotations() + encoderOffsetRotations;
        if (encoderRotations >= MAX_ROTATIONS && appliedVolts > 0.0) {
            appliedVolts = 0.0;
        }
        if (encoderRotations <= MIN_ROTATIONS && appliedVolts < 0.0) {
            appliedVolts = 0.0;
        }

        sim.setInputVoltage(appliedVolts);
        sim.update(LOOP_PERIOD_SECS);

        // sim motors are always "connected"
        inputs.leaderConnected = true;
        inputs.followerConnected = true;
        inputs.canrangeConnected = true;

        inputs.positionRotations = simMotorRotations() + encoderOffsetRotations;
        inputs.velocityRotationsPerSec = sim.getVelocity() * MOTOR_ROTATIONS_PER_METER;
        inputs.appliedVolts = appliedVolts;
        inputs.leaderCurrentAmps = sim.getCurrentDraw() / 2.0;
        inputs.followerCurrentAmps = sim.getCurrentDraw() / 2.0;

        // fake CANrange: always reads the true distance (home distance + true height)
        inputs.canrangeDistanceMeters = CANRANGE_HOME_DISTANCE + sim.getPosition();
        inputs.canrangeValid = true;
    }

    @Override
    public void setTargetRotations(double rotations) {
        closedLoop = true;
        // convert from "encoder rotations" back to true sim rotations
        targetRotations = rotations - encoderOffsetRotations;
    }

    @Override
    public void setVoltage(double volts) {
        closedLoop = false;
        openLoopVolts = volts;
    }

    @Override
    public void stop() {
        closedLoop = false;
        openLoopVolts = 0.0;
    }

    @Override
    public void resetRotations(double rotations) {
        encoderOffsetRotations = rotations - simMotorRotations();
    }
}
