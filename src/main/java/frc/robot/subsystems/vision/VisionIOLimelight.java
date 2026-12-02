package frc.robot.subsystems.vision;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.util.BetterPoseEstimate;
import frc.robot.util.LLCamera;
import frc.robot.util.LimelightHelpers.RawFiducial;

/**
 * Real-hardware implementation of {@link VisionIO} for a Limelight. This is the only place that
 * touches {@link LLCamera} and the Limelight NetworkTables entries.
 *
 * <p>LLCamera already drops repeated frames (returns null), so everything that reaches the
 * subsystem is a new measurement. Per-tag data is taken from the estimate's own rawFiducials, which
 * LLCamera parses from the same botpose array as the pose — never from the separate "rawfiducials"
 * entry, which can belong to a different frame.
 */
public class VisionIOLimelight implements VisionIO {
  private static final TagObservation[] NO_TAGS = new TagObservation[0];
  private static final PoseObservation[] NO_POSES = new PoseObservation[0];
  private static final double[] NO_HW = new double[0];
  private static final double STALENESS_THRESHOLD = 0.5; // seconds

  private final LLCamera camera;
  private final NetworkTableEntry hb;
  private final NetworkTableEntry hw;

  public VisionIOLimelight(String name) {
    this.camera = new LLCamera(name);
    NetworkTable table = NetworkTableInstance.getDefault().getTable(name);
    this.hb = table.getEntry("hb");
    this.hw = table.getEntry("hw");
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = isOnline();
    inputs.mt1Tags = NO_TAGS;
    inputs.mt2Tags = NO_TAGS;
    inputs.poseObservations = NO_POSES;

    if (!inputs.connected) {
      inputs.fps = 0.0;
      inputs.tempC = 0.0;
      return;
    }

    // VERIFY the indices against your LLOS version's "hw" entry.
    double[] h = hw.getDoubleArray(NO_HW);
    if (h.length >= 4) {
      inputs.fps = h[0];
      inputs.tempC = h[3];
    }

    BetterPoseEstimate mt1 = camera.getBetterPoseEstimate();
    BetterPoseEstimate mt2 = camera.getPoseEstimateMegatag2();
    boolean hasMt1 = mt1 != null && mt1.tagCount > 0;
    boolean hasMt2 = mt2 != null && mt2.tagCount > 0;
    if (!hasMt1 && !hasMt2) return;

    PoseObservation[] obs = new PoseObservation[(hasMt1 ? 1 : 0) + (hasMt2 ? 1 : 0)];
    int k = 0;
    if (hasMt1) {
      inputs.mt1Tags = toTags(mt1.rawFiducials);
      obs[k++] = toObservation(mt1);
    }
    if (hasMt2) {
      inputs.mt2Tags = toTags(mt2.rawFiducials);
      obs[k++] = toObservation(mt2);
    }
    inputs.poseObservations = obs;
  }

  private boolean isOnline() {
    long lastChangeMicros = hb.getLastChange();
    if (lastChangeMicros == 0) return false;
    return (RobotController.getFPGATime() - lastChangeMicros) / 1_000_000.0 < STALENESS_THRESHOLD;
  }

  /** Null-safe: LLCamera leaves null entries when the array size doesn't match the tag count. */
  private static TagObservation[] toTags(RawFiducial[] raw) {
    if (raw == null || raw.length == 0) return NO_TAGS;
    int n = 0;
    for (RawFiducial rf : raw) if (rf != null) n++;
    if (n == 0) return NO_TAGS;
    TagObservation[] out = new TagObservation[n];
    int k = 0;
    for (RawFiducial rf : raw) {
      if (rf == null) continue;
      out[k++] =
          new TagObservation(
              rf.id, rf.ambiguity, rf.distToCamera, rf.distToRobot, rf.ta, rf.txnc, rf.tync);
    }
    return out;
  }

  // VERIFY: BetterPoseEstimate field names for tagSpan / avgTagArea / latency / rawFiducials.
  // They mirror LimelightHelpers.PoseEstimate and the constructor call in LLCamera.
  private static PoseObservation toObservation(BetterPoseEstimate e) {
    return new PoseObservation(
        e.timestampSeconds,
        e.pose3d,
        e.tagCount,
        e.avgTagDist,
        e.tagSpan,
        e.avgTagArea,
        e.latency,
        e.isMegaTag2 ? PoseObservationType.MEGATAG_2 : PoseObservationType.MEGATAG_1);
  }
}
