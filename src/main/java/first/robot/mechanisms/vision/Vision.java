package first.robot.mechanisms.vision;

import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Timer;

public class Vision {
    private final Consumer<TimestampedVisionUpdate> visionConsumer;
    private final Supplier<Rotation2d> headingSupplier;
    private final VisionCamera[] cameras;

    public Vision(
        Consumer<TimestampedVisionUpdate> visionConsumer,
        Supplier<Rotation2d> headingSupplier,
        VisionCamera... cameras) {
        this.visionConsumer = visionConsumer;
        this.headingSupplier = headingSupplier;
        this.cameras = cameras;

        Scheduler.getDefault().addPeriodic(this::periodic);
    }

    private void periodic() {
        double timestamp = Timer.getTimestamp();
        Rotation2d heading = headingSupplier.get();
        Logger.recordOutput("Vision/HeadingSent", heading);

        for (VisionCamera camera : cameras) {
            camera.updateHeading(timestamp, heading);
            camera.updateIO();

            for (TimestampedVisionUpdate update : camera.getVisionEstimates()) {
                visionConsumer.accept(update);
            }
        }
    }

    public void resetHeading(double timestamp, Rotation2d heading) {
        Logger.recordOutput("Vision/HeadingResetTo", heading);
        for (VisionCamera camera : cameras) {
            camera.resetHeading(timestamp, heading);
        }
    }
}
