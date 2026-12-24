package frc.robot.subsystems.auto.BLine;

import bline.field.BLineField;
import bline.path.Path;
import frc.robot.util.AllianceFlipUtil;
import java.util.List;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.wpilib.driverstation.RobotState;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Tunables;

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

    // Tunables.publish("SmartDashboard/Selected auto", getField());
    Tunables.publish("SmartDashboard/Start pose", autonomousField.getStartPose());

    return () -> {
      if (RobotState.isEnabled()) return;
      boolean flip = AllianceFlipUtil.isRedAlliance();
      boolean mirror = autos.isMirrored();
      List<Path> selectedPaths = autos.getSelectedPaths();

      /* Transform copies so dashboard refreshes never alter the paths used by the follower.
       * Only the first leg supplies the starting pose for a multi-leg routine. */
      for (int i = 0; i < selectedPaths.size(); i++) {
        Path preview = Autos.transformedPath(selectedPaths.get(i), flip, mirror);
        if (!preview.isValid()) continue;
        BLineField.drawPath(field, "Preview", preview);
        if (i == 0) autonomousField.getStartPose().setRobotPose(preview.getStartPose());
      }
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
}
