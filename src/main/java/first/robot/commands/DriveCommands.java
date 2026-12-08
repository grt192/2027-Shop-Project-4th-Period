package first.robot.commands;

import static first.robot.constants.AutoConstants.*;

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
import com.pathplanner.lib.util.FlippingUtil;
import first.robot.constants.DriveConstants;
import first.robot.constants.FieldConstants;
import first.robot.mechanisms.drive.Drive;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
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
              DriveConstants.WHEEL_RADIUS_METERS,
              DriveConstants.MAX_LINEAR_SPEED_MPS,
              WHEEL_COF,
              DCMotor.getKrakenX60(1),
              DriveConstants.Drive.GEAR_REDUCTION,
              DriveConstants.Drive.STATOR_CURRENT_LIMIT_AMPS,
              1),
          DriveConstants.MODULE_TRANSLATIONS);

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

  // RED / BLUE FLIPPING:
  //paths and poses are all made for the BLUE side, on red they get flipped to the other side
  //pathplanner assumes a full size field unless we tell it the shop field size
  //(the shop field is rotated 180 degrees for red, which is pathplanner's default flip type)
  static {
    FlippingUtil.fieldSizeX = FieldConstants.FIELD_LENGTH_METERS;
    FlippingUtil.fieldSizeY = FieldConstants.FIELD_WIDTH_METERS;
  }

  //true when the driver station says we're red (blue if it doesnt know yet)
  public static boolean isRedAlliance() {
    return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
  }

  //takes a blue side pose and gives back the matching red side pose when we're red
  public static Pose2d flipForAlliance(Pose2d bluePose) {
    return isRedAlliance() ? FlippingUtil.flipFieldPose(bluePose) : bluePose;
  }

  // FOLLOW A PATH:
  //follows a path, the supplier makes/loads the path when the command starts
  public static Command followPath(
      Drive swerve, Supplier<PathPlannerPath> pathSupplier, String name) {
    return swerve
        .run(coroutine -> {
          PathPlannerPath path = pathSupplier.get();
          if (path == null) {
            return; //no path (already there, or file didnt load)
          }

          //on red, flip the path to the other side of the field
          //(checked when the command starts, so the alliance is already known)
          if (isRedAlliance() && !path.preventFlipping) {
            path = path.flipPath();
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
        //if something cancels the path early (button released, auto ends), stop too
        .whenCanceled(swerve::stop)
        .named(name);
  }

  // FOLLOW A PATH FILE:
  //follows a path drawn in the pathplanner app
  //pathName = the file name without .path (src/main/deploy/pathplanner/paths/pathName.path)
  public static Command followPath(Drive swerve, String pathName) {
    //loads the file now (not when the command starts) so a bad file shows up early
    PathPlannerPath path = loadPath(pathName);
    return followPath(swerve, () -> path, "Path." + pathName);
  }

  //loads a path file, returns null (and reports an error) if it cant be loaded
  //pathplanner remembers files it already loaded, so calling this again is fast
  public static PathPlannerPath loadPath(String pathName) {
    try {
      return PathPlannerPath.fromPathFile(pathName);
    } catch (Exception e) {
      DriverStationErrors.reportError(
          "Failed to load path " + pathName + ": " + e.getMessage(), false);
      return null;
    }
  }

  //tells odometry the robot is sitting at the start of this path
  //(the robot has to actually be placed there, facing the path's starting angle)
  public static void resetToPathStart(Drive swerve, String pathName) {
    PathPlannerPath path = loadPath(pathName);
    if (path == null) {
      return;
    }
    path.getStartingHolonomicPose().ifPresent(pose -> swerve.setPose(flipForAlliance(pose)));
  }

  // DRIVE TO A SPOT:
  //makes a straight path from where the robot is to the target, then follows it
  public static Command driveToPose(Drive swerve, Supplier<Pose2d> target, String name) {
    return followPath(
        swerve,
        () -> {
          Pose2d start = swerve.getPose();
          Pose2d end = flipForAlliance(target.get()); //targets are blue side poses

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
          PathPlannerPath path =
              new PathPlannerPath(
                  waypoints,
                  CONSTRAINTS,
                  new IdealStartingState(0.0, start.getRotation()),
                  new GoalEndState(0.0, end.getRotation()));
          //this path already ends at the right side's pose, so followPath shouldnt flip it again
          path.preventFlipping = true;
          return path;
        },
        name);
  }
}