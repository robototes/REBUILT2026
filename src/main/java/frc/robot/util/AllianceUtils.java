package frc.robot.util;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;

public final class AllianceUtils {
  public static final Field FIELD_LAYOUT = loadField();

  private static Field loadField() {
    // Match Limelight wpiblue and the coordinates in our 2026 autonomous paths.
    Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
    field.setOrigin(Field.OriginPosition.BLUE_ALLIANCE_WALL_RIGHT_SIDE);
    return field;
  }

  private static final Translation2d REDHUB_TRANSLATION2D =
      FIELD_LAYOUT
          .getTagPose(2)
          .get()
          .getTranslation()
          .toTranslation2d()
          .interpolate(FIELD_LAYOUT.getTagPose(5).get().getTranslation().toTranslation2d(), 0.5);

  private static final Translation2d BLUEHUB_TRANSLATION2D =
      FIELD_LAYOUT
          .getTagPose(18)
          .get()
          .getTranslation()
          .toTranslation2d()
          .interpolate(FIELD_LAYOUT.getTagPose(21).get().getTranslation().toTranslation2d(), 0.5);

  public static boolean isBlue() {
    if (!MatchState.getAlliance().isEmpty()) {
      return MatchState.getAlliance().get().equals(Alliance.BLUE);
    }
    return false;
  }

  public static boolean isRed() {
    if (!MatchState.getAlliance().isEmpty()) {
      return MatchState.getAlliance().get().equals(Alliance.RED);
    }
    return false;
  }

  public static Translation2d getHubTranslation2d() {
    return isRed() ? REDHUB_TRANSLATION2D : BLUEHUB_TRANSLATION2D;
  }
}
