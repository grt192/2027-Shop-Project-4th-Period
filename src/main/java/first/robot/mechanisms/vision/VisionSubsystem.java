package first.robot.mechanisms.vision;

import static first.robot.constants.FieldConstants.*;
import static first.robot.constants.VisionConstants.*;

import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class VisionSubsystem {
  private final VisionConsumer consumer;
  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;

  //consumer = where good readings go (swerve)
  public VisionSubsystem(VisionConsumer consumer, VisionIO... io) {
    this.consumer = consumer;
    this.io = io;
    inputs = new VisionIOInputsAutoLogged[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
    }

    //runs periodic() every loop
    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  private void periodic() {
    List<Pose3d> acceptedPoses = new ArrayList<>();
    List<Pose3d> rejectedPoses = new ArrayList<>();

    for (int cam = 0; cam < io.length; cam++) {
      io[cam].updateInputs(inputs[cam]);
      Logger.processInputs("Vision/Camera" + cam, inputs[cam]);

      for (var obs : inputs[cam].poseObservations) {
        //throws out readings that are probably wrong
        boolean reject =
            obs.tagCount() == 0
                || (obs.tagCount() == 1 && obs.ambiguity() > MAX_AMBIGUITY)
                || Math.abs(obs.pose().getZ()) > MAX_Z_ERROR
                || obs.pose().getX() < 0.0
                || obs.pose().getX() > FIELD_LENGTH_METERS
                || obs.pose().getY() < 0.0
                || obs.pose().getY() > FIELD_WIDTH_METERS;

        if (reject) {
          rejectedPoses.add(obs.pose());
          continue;
        }
        acceptedPoses.add(obs.pose());

        //trusts far tags less, more tags more
        double factor = Math.pow(obs.averageTagDistance(), 2.0) / obs.tagCount();
        double linearStdDev = LINEAR_STD_DEV_BASELINE * factor;
        double angularStdDev = ANGULAR_STD_DEV_BASELINE * factor;
        if (cam < CAMERA_STD_DEV_FACTORS.length) {
          linearStdDev *= CAMERA_STD_DEV_FACTORS[cam];
          angularStdDev *= CAMERA_STD_DEV_FACTORS[cam];
        }

        consumer.accept(
            obs.pose().toPose2d(),
            obs.timestamp(),
            VecBuilder.fill(linearStdDev, linearStdDev, angularStdDev));
      }
    }

    //shows up in advantagescope field view
    Logger.recordOutput("Vision/AcceptedPoses", acceptedPoses.toArray(new Pose3d[0]));
    Logger.recordOutput("Vision/RejectedPoses", rejectedPoses.toArray(new Pose3d[0]));
  }

  //anything that takes a vision reading (swerve)
  @FunctionalInterface
  public interface VisionConsumer {
    void accept(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }
}