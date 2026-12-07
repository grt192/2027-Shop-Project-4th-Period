package first.robot.commands;

import static first.robot.constants.AutoConstants.*;
import static first.robot.constants.SwerveConstants.*;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.IdealStartingState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.Waypoint;
import com.pathplanner.lib.trajectory.PathPlannerTrajectory;
import com.pathplanner.lib.trajectory.PathPlannerTrajectoryState;
import first.robot.mechanisms.drive.SwerveSubsystem;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.system.DCMotor;
import org.wpilib.system.Timer;

//commands v3 path following using pathplanner's path math
//(pathplanner's own AutoBuilder commands are commands v2, so we dont use them)
public final class DriveCommands {
  private DriveCommands() {}

  // PATHPLANNER SETUP:
  //robot info pathplanner uses to plan realistic speeds
  private static final RobotConfig ROBOT_CONFIG =
      new RobotConfig(
          ROBOT_MASS_KG,
          ROBOT_MOI,
          new ModuleConfig(
              WHEEL_RADIUS_METERS,
              MAX_SPEED_METERS_PER_SEC,
              WHEEL_COF,
              DCMotor.getKrakenX60(1),
              DRIVE_GEAR_RATIO,
              DRIVE_CURRENT_LIMIT_AMPS,
              1),
          FL_POSITION,
          FR_POSITION,
          BL_POSITION,
          BR_POSITION);

  //speed limits for on-the-fly paths
  private static final PathConstraints CONSTRAINTS =
      new PathConstraints(
          MAX_VELOCITY_MPS,
          MAX_ACCEL_MPS_SQ,
          MAX_ANGULAR_VELOCITY_RAD_PER_SEC,
          MAX_ANGULAR_ACCEL_RAD_PER_SEC_SQ,
          12.0);

  //PID that keeps the robot on the path
  private static final PPHolonomicDriveController CONTROLLER =
      new PPHolonomicDriveController(
          new PIDConstants(TRANSLATION_KP, 0.0, 0.0), new PIDConstants(ROTATION_KP, 0.0, 0.0));

  // FOLLOW A PATH:
  //follows a path, the supplier makes/loads the path when the command starts
  public static Command followPath(
      SwerveSubsystem swerve, Supplier<PathPlannerPath> pathSupplier, String name) {
    return swerve
        .run(coroutine -> {
          PathPlannerPath path = pathSupplier.get();
          if (path == null) {
            return; //no path (already there, or file didnt load)
          }

          //turns the path into a timed plan starting from how the robot is moving now
          PathPlannerTrajectory trajectory =
              path.generateTrajectory(
                  swerve.getChassisVelocities(), swerve.getRotation(), ROBOT_CONFIG);
          CONTROLLER.reset(swerve.getPose(), swerve.getChassisVelocities());

          //every loop: find where we should be now, drive toward it
          double startTime = Timer.getTimestamp();
          double elapsed = 0.0;
          while (elapsed < trajectory.getTotalTimeSeconds()) {
            elapsed = Timer.getTimestamp() - startTime;
            PathPlannerTrajectoryState target = trajectory.sample(elapsed);
            Logger.recordOutput("Auto/TargetPose", target.pose);
            swerve.runVelocity(CONTROLLER.calculateRobotRelativeSpeeds(swerve.getPose(), target));
            coroutine.yield(); //wait for next loop
          }

          //done, stop
          swerve.runVelocity(new ChassisVelocities());
        })
        .named(name);
  }

  // DRIVE TO A SPOT:
  //makes a straight path from where the robot is to the target, then follows it
  public static Command driveToPose(SwerveSubsystem swerve, Supplier<Pose2d> target, String name) {
    return followPath(
        swerve,
        () -> {
          Pose2d start = swerve.getPose();
          Pose2d end = target.get();

          //already there, skip
          if (start.getTranslation().getDistance(end.getTranslation())
              < AT_POSE_TOLERANCE_METERS) {
            return null;
          }

          //direction the robot travels (not the way it faces)
          Rotation2d travel = new Rotation2d(end.getX() - start.getX(), end.getY() - start.getY());
          List<Waypoint> waypoints =
              PathPlannerPath.waypointsFromPoses(
                  new Pose2d(start.getTranslation(), travel),
                  new Pose2d(end.getTranslation(), travel));

          //start facing the way it faces now, end facing the target angle, stopped
          return new PathPlannerPath(
              waypoints,
              CONSTRAINTS,
              new IdealStartingState(0.0, start.getRotation()),
              new GoalEndState(0.0, end.getRotation()));
        },
        name);
  }
}