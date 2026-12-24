package frc.robot.util;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.command2.button.Trigger;
import frc.robot.subsystems.drivebase.CommandSwerveDrivetrain;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;

public class GetTargetFromPose {
  private static Field aprilTagFieldLayout =
      Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  // Robot with bumpers is 36.875 inches by 30.750 inches
  private static Transform2d robotOffsetFromTag =
      new Transform2d(
          new Translation2d(UnitConversions.inchesToMeters(30.750 / 2), 0), Rotation2d.fromDegrees(180));
  private static Pose2d redHub =
      aprilTagFieldLayout.getTagPose(10).get().toPose2d().plus(robotOffsetFromTag);
  private static Pose2d blueHub =
      aprilTagFieldLayout.getTagPose(26).get().toPose2d().plus(robotOffsetFromTag);

  private static final Translation2d pointLeftFieldTop = new Translation2d(2, 6);
  private static final Translation2d pointLeftFieldBottom = new Translation2d(2, 2);
  private static final Translation2d pointRightFieldTop = new Translation2d(14, 6);
  private static final Translation2d pointRightFieldBottom = new Translation2d(14, 2);

  private static final double fieldLength = UnitConversions.inchesToMeters(651.2);
  private static final double fieldWidth = UnitConversions.inchesToMeters(317.7);
  private static final double allianceLineX = UnitConversions.inchesToMeters(158.6);
  private static final double robotOffset = UnitConversions.inchesToMeters(15);

  // BALLING INSTRUCTIONS
  // ONLY USE THIS FOR A BASKETBALL HOOP. If you want to score into a cardboard box dont use this
  // instead just zero infront of the box and the robot will score normally into the box
  // Switch to red alliance (I did this from behind this the hoop if you are doing it from the front
  // use blue) then go into advantage scope to turn on "Balling". After that go to the
  // center grey line of the court and then line up the bumper gap with the gray line and the turret
  // side of the robot on the edge of the thick black line
  public static LoggedNetworkBoolean BALLING =
      new LoggedNetworkBoolean("Tuning/NotTuning/Balling", false);
  private static Translation2d BALLING_POSE = new Translation2d(-0.9779, -0.2286);
  private static Pose2d RIGHT_BASKETBALL_COURT_CORNER = new Pose2d(0, 0, new Rotation2d());

  public static Translation2d getTargetLocation(CommandSwerveDrivetrain drivetrain) {
    if (BALLING.get()) {
      return BALLING_POSE;
    }
    if (AllianceUtils.isBlue()) {
      if (drivetrain.getState().Pose.getX() <= allianceLineX + robotOffset) {
        return AllianceUtils.getHubTranslation2d();
      } else if (drivetrain.getState().Pose.getY() >= (fieldWidth / 2)) {
        return pointLeftFieldTop;
      } else {
        return pointLeftFieldBottom;
      }
    } else if (AllianceUtils.isRed()) {
      if (drivetrain.getState().Pose.getX() >= (fieldLength - allianceLineX - robotOffset)) {
        return AllianceUtils.getHubTranslation2d();
      } else if (drivetrain.getState().Pose.getY() >= (fieldWidth / 2)) {
        return pointRightFieldTop;
      } else {
        return pointRightFieldBottom;
      }
    } else {
      return AllianceUtils.getHubTranslation2d();
    }
  }

  public static Translation2d getTargetLocation(Pose2d pose) {
    if (BALLING.get()) {
      return BALLING_POSE;
    }
    if (AllianceUtils.isBlue()) {
      if (pose.getX() <= allianceLineX + robotOffset) {
        return AllianceUtils.getHubTranslation2d();
      } else if (pose.getY() >= (fieldWidth / 2)) {
        return pointLeftFieldTop;
      } else {
        return pointLeftFieldBottom;
      }
    } else if (AllianceUtils.isRed()) {
      if (pose.getX() >= (fieldLength - allianceLineX - robotOffset)) {
        return AllianceUtils.getHubTranslation2d();
      } else if (pose.getY() >= (fieldWidth / 2)) {
        return pointRightFieldTop;
      } else {
        return pointRightFieldBottom;
      }
    } else {
      return AllianceUtils.getHubTranslation2d();
    }
  }

  public static Trigger autoShoot(CommandSwerveDrivetrain drivetrain) {
    return new Trigger(
        () -> {
          if (RobotState.isAutonomousEnabled()) return false;
          if (BALLING.get()) return false;

          var shiftInfo = HubShiftUtil.getShiftedShiftInfo();

          boolean pastAllianceLine =
              AllianceUtils.isBlue()
                  ? drivetrain.getState().Pose.getX() > (allianceLineX + robotOffset)
                  : drivetrain.getState().Pose.getX() < (fieldLength - allianceLineX - robotOffset);

          if (!shiftInfo.active() && shiftInfo.remainingTime() > 5.0 && pastAllianceLine) {
            return true;
          }

          if ((shiftInfo.active()) && !pastAllianceLine) {
            return true;
          }

          return false;
        });
  }

  public static Pose2d getRestPose() {
    if (BALLING.get()) return RIGHT_BASKETBALL_COURT_CORNER;
    return AllianceUtils.isRed() ? redHub : blueHub;
  }
}
