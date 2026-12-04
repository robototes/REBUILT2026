package frc.robot.subsystems.vision;

import edu.wpi.first.math.geometry.Pose3d;
import org.littletonrobotics.junction.AutoLog;

/**
 * Hardware abstraction for a single vision camera. One instance of an implementation exists per
 * camera. Everything that comes from outside the robot code (Limelight heartbeat, AprilTags, pose
 * estimates) lives in {@link VisionIOInputs} so AdvantageKit can log and replay it.
 *
 * <p>Tag data is split per solve (mt1Tags / mt2Tags) because each botpose array carries its own
 * per-tag block. That guarantees the tags used for gating come from the same frame, and the same
 * solve, as the pose they describe.
 */
public interface VisionIO {

  @AutoLog
  public static class VisionIOInputs {
    /** True if the camera's heartbeat is fresh. */
    public boolean connected = false;

    /** Limelight pipeline frame rate. A drop here explains "vision got worse" instantly. */
    public double fps = 0.0;

    /** Limelight temperature (C). Thermal throttling shows up here. */
    public double tempC = 0.0;

    /** Per-tag data parsed from the same array as the MegaTag1 pose (empty if no new MT1). */
    public TagObservation[] mt1Tags = new TagObservation[0];

    /** Per-tag data parsed from the same array as the MegaTag2 pose (empty if no new MT2). */
    public TagObservation[] mt2Tags = new TagObservation[0];

    /**
     * NEW pose estimates only (the IO layer drops repeats). Order: MegaTag1 first, then MegaTag2.
     */
    public PoseObservation[] poseObservations = new PoseObservation[0];
  }

  /** Per-tag data reported by the camera. {@code area} is percent of image (Limelight "ta"). */
  public static record TagObservation(
      int id,
      double ambiguity,
      double distToCamera,
      double distToRobot,
      double area,
      double txnc,
      double tync) {}

  public static enum PoseObservationType {
    MEGATAG_1,
    MEGATAG_2
  }

  /** A single field-relative pose estimate. Timestamp is in FPGA seconds (latency-adjusted). */
  public static record PoseObservation(
      double timestamp,
      Pose3d pose,
      int tagCount,
      double averageTagDistance,
      double tagSpan,
      double averageTagArea,
      double latencyMs,
      PoseObservationType type) {}

  /** Reads the camera and fills {@code inputs}. */
  public default void updateInputs(VisionIOInputs inputs) {}
}
