package frc.robot.subsystems.auto.BLine;

import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.Selectable;
import frc.robot.lib.BLine.BLineField;
import frc.robot.lib.BLine.Path;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

public class BLinesField {
  private static final double DEFAULT_PLAYBACK_SPEED = 1.0;

  private static final Field2d field = new Field2d();
  private final Field2d fieldPoseStart = new Field2d();

  /* ---------------- NetworkTables init ---------------- */

  public static Runnable initSmartDashBoard(
      Supplier<String> tabName, int columnIndex, int rowIndex, Autos autos) {

    NetworkTableEntry speedMultiplier =
        NetworkTableInstance.getDefault().getTable("Autos").getEntry("DisplaySpeed");

    speedMultiplier.setDouble(DEFAULT_PLAYBACK_SPEED);

    BLinesField autonomousField =
        new BLinesField(() -> speedMultiplier.getDouble(DEFAULT_PLAYBACK_SPEED));

    // SmartDashboard.putData("Selected auto", getField());
    SmartDashboard.putData("Start pose", autonomousField.getStartPose());

    return () -> {
      List<Path> selectedPaths = autos.getSelectedPaths();

      for (Path path : selectedPaths) {
        BLineField.drawPath(field, "Preview", path);
      }

      autonomousField.update(autos.getSelectedPath(), autos);
    };
  }

  /* ---------------- Display ---------------- */

  /* ---------------- Auto data ---------------- */

  private int trajectoryIndex = 0;

  /* ---------------- Time ---------------- */

  private final DoubleSupplier speedMultiplier;
  private double lastFPGATime;
  private double lastTrajectoryTimeOffset;

  /* ---------------- State tracking ---------------- */

  private Optional<String> lastName = Optional.empty();

  /* ---------------- Constructors ---------------- */

  public BLinesField() {
    this(() -> 1.0);
  }

  public BLinesField(double speedMultiplier) {
    this(() -> speedMultiplier);
  }

  public BLinesField(DoubleSupplier speedMultiplier) {
    this.speedMultiplier = speedMultiplier;
  }

  /* ---------------- Accessors ---------------- */

  public static Field2d getField() {
    return field;
  }

  public Field2d getStartPose() {
    return fieldPoseStart;
  }

  /* ---------------- Pose update ---------------- */

  /* ---------------- Periodic update ---------------- */

  public void update(Path autoPath, Autos autos) {

    fieldPoseStart.setRobotPose(autoPath.getStartPose());
    if (RobotState.isEnabled()) {
      return;
    }

    if (!autoPath.isValid()) {

      return;
    }
  }

  /* ---------------- Timing ---------------- */

}
