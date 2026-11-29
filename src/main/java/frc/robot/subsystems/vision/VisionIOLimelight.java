package frc.robot.subsystems.vision;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.util.BetterPoseEstimate;
import frc.robot.util.LLCamera;
import frc.robot.util.LimelightHelpers.RawFiducial;

/**
 * Real-hardware implementation of {@link VisionIO} for a Limelight. This is the only place that
 * touches {@link LLCamera}, the Limelight NetworkTables entries, and the FPGA clock for the
 * heartbeat check.
 */
public class VisionIOLimelight implements VisionIO {
  private static final TagObservation[] NO_FIDUCIALS = new TagObservation[0];
  private static final PoseObservation[] NO_POSES = new PoseObservation[0];
  private static final double STALENESS_THRESHOLD = 1.0; // seconds

  private final LLCamera camera;
  private final NetworkTable table;

  public VisionIOLimelight(String name) {
    this.camera = new LLCamera(name);
    this.table = NetworkTableInstance.getDefault().getTable(name);
  }

  @Override
  public void updateInputs(VisionIOInputs inputs) {
    inputs.connected = isOnline();

    if (!inputs.connected) {
      inputs.fiducials = NO_FIDUCIALS;
      inputs.poseObservations = NO_POSES;
      return;
    }

    RawFiducial[] rawFiducials = camera.getRawFiducials();
    if (rawFiducials == null || rawFiducials.length == 0) {
      inputs.fiducials = NO_FIDUCIALS;
    } else {
      TagObservation[] fiducials = new TagObservation[rawFiducials.length];
      for (int i = 0; i < rawFiducials.length; i++) {
        RawFiducial rf = rawFiducials[i];
        fiducials[i] = new TagObservation(rf.id, rf.ambiguity, rf.distToCamera, rf.distToRobot);
      }
      inputs.fiducials = fiducials;
    }

    BetterPoseEstimate mt1 = camera.getBetterPoseEstimate();
    BetterPoseEstimate mt2 = camera.getPoseEstimateMegatag2();
    boolean hasMt1 = mt1 != null && mt1.tagCount > 0;
    boolean hasMt2 = mt2 != null && mt2.tagCount > 0;

    if (hasMt1 && hasMt2) {
      inputs.poseObservations = new PoseObservation[] {toObservation(mt1), toObservation(mt2)};
    } else if (hasMt1) {
      inputs.poseObservations = new PoseObservation[] {toObservation(mt1)};
    } else if (hasMt2) {
      inputs.poseObservations = new PoseObservation[] {toObservation(mt2)};
    } else {
      inputs.poseObservations = NO_POSES;
    }
  }

  private boolean isOnline() {
    long lastChange = table.getEntry("hb").getLastChange();
    if (lastChange == 0) return false;
    // milliseconds to seconds
    double lastChangeSecs = lastChange / 1_000_000.0;
    return (Timer.getFPGATimestamp() - lastChangeSecs) < STALENESS_THRESHOLD;
  }

  private static PoseObservation toObservation(BetterPoseEstimate estimate) {
    return new PoseObservation(
        estimate.timestampSeconds,
        estimate.pose3d,
        estimate.tagCount,
        estimate.avgTagDist,
        estimate.isMegaTag2 ? PoseObservationType.MEGATAG_2 : PoseObservationType.MEGATAG_1);
  }
}
