package frc.robot.subsystems.vision;

import com.ctre.phoenix6.Utils;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Hardware;
import frc.robot.sim.ShowVisionOnField;
import frc.robot.subsystems.drivebase.CommandSwerveDrivetrain;
import frc.robot.subsystems.vision.VisionIO.PoseObservation;
import frc.robot.subsystems.vision.VisionIO.PoseObservationType;
import frc.robot.subsystems.vision.VisionIO.TagObservation;
import frc.robot.util.AllianceUtils;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class VisionSubsystem extends SubsystemBase {

  private static final String[] CAMERA_NAMES = {
    Hardware.LIMELIGHT_A, Hardware.LIMELIGHT_B, Hardware.LIMELIGHT_C
  };
  private static final int CAM_A = 0;
  private static final int CAM_B = 1;
  private static final int CAM_C = 2;
  private static final TagObservation[] EMPTY_FIDUCIALS = new TagObservation[0];
  private static final PoseObservation[] EMPTY_POSES = new PoseObservation[0];

  public boolean limelightaOnline = false;
  public boolean limelightbOnline = false;
  public boolean limelightcOnline = false;

  private static final String VISION_TABLE = "vision/";

  private static LoggedNetworkNumber A_XY_MT2 =
      new LoggedNetworkNumber("Tuning/vision/A_XY_MT2", 0.07);
  private static LoggedNetworkNumber A_XY_MT1 =
      new LoggedNetworkNumber("Tuning/vision/A_XY_MT1", 0.09);
  private static LoggedNetworkNumber P_XY = new LoggedNetworkNumber("Tuning/vision/P_XY", 1.4);

  // MT1 penalty multiplier for the full 6DOF solve bleeding rotation into translation.
  // 1.3 is a reasonable starting point — increase if MT1 is overconfident vs MT2.
  private static LoggedNetworkNumber MT1_ROTATION_PENALTY =
      new LoggedNetworkNumber("/vision/mt1RotationPenalty", 1.3);

  // Minimum angular baseline (radians) below which we treat the geometry as degenerate.
  // Prevents division explosion for nearly-collinear tags or single-tag observations.
  private static final double MIN_ANGULAR_BASELINE = 0.05;

  // How much to reduce std devs when defense slip is detected.
  // <1.0 = trust vision more (0.5 = half the std dev = 4x the filter weight).
  // Tune this at practice with someone actively defending.
  private static LoggedNetworkNumber DEFENSE_STD_DEV_SCALE =
      new LoggedNetworkNumber("Tuning/vision/defenseStdDevScale", 0.5);

  private static class VisionConstants {
    private static final double STD_DEVS_MT1_THETA = Math.PI / 60;

    // Ambiguity gating
    private static final double MAX_AMBIGUITY = 0.4;

    // Range gates
    private static final double MAX_DISTANCE_MT1 = 2.0;
    private static final double MAX_DISTANCE_MT2 = 5.0;

    // Pose 3D sanity
    private static final double ROTATION_TOLERANCE = 12.0;

    // Field boundary
    private static final double FIELD_MARGIN = 0.5;
    private static final double FIELD_X_MAX =
        AllianceUtils.FIELD_LAYOUT.getFieldLength() + FIELD_MARGIN;
    private static final double FIELD_Y_MAX =
        AllianceUtils.FIELD_LAYOUT.getFieldWidth() + FIELD_MARGIN;

    // Normal vision-to-vision plausibility limit
    private static final double MAX_VISION_IMPLIED_SPEED = 7.0; // m/s

    // Under defense, robots can be shoved rapidly by contact.
    // The gate is widened but not eliminated — 12 m/s is still physically impossible.
    private static final double MAX_VISION_IMPLIED_SPEED_DEFENSE = 12.0; // m/s

    // Inter-tag consistency
    private static final double SPREAD_REJECT = 0.50; // meters RMS — hard reject
    private static final double SPREAD_INFLATE_START = 0.10; // meters RMS — begin inflation

    // Odometry reset thresholds
    private static final double RESET_MAX_AMBIGUITY = 0.15;
    private static final int RESET_MIN_TAGS = 2;

    // Shared cooldown between all translation resets (off-field and defense).
    // Prevents thrashing when vision and odometry disagree rapidly.
    private static final double RESET_COOLDOWN = 0.5; // seconds

    // DEFENSE_SPIN_OMEGA: high rotational speed with low translation suggests
    // being spun by an opponent rather than self-powered turning.
    // DEFENSE_SPIN_MAX_TRANSLATION: upper bound on translation speed to
    // qualify the spin signal.
    // DEFENSE_DIVERGE_BASE: minimum vision-odometry gap (meters) before the
    // disagreement signal fires regardless of elapsed time.
    // DEFENSE_DRIFT_RATE: expected odometry drift per second under normal
    // wheel noise — disagreement above (rate × dt + base) is attributed to slip.
    private static final double DEFENSE_SPIN_OMEGA = 2.5; // rad/s
    private static final double DEFENSE_SPIN_MAX_TRANSLATION = 1.0; // m/s
    private static final double DEFENSE_DIVERGE_BASE = 0.30; // meters
    private static final double DEFENSE_DRIFT_RATE = 0.02; // meters per second

    // Defense hard-reset thresholds. Stricter than the normal reset bar because
    // a hard snap to a bad vision reading is worse than drifted odometry.
    // Only fires when odometry disagrees with high-confidence vision by more
    // than DEFENSE_RESET_DISAGREEMENT meters while underDefense is true.
    private static final double DEFENSE_RESET_DISAGREEMENT = 0.4; // meters
    private static final double DEFENSE_RESET_MAX_AMBIGUITY = 0.15;
    private static final int DEFENSE_RESET_MIN_TAGS = 2;
    private static final double DEFENSE_RESET_MAX_SPREAD = 0.10; // meters RMS
  }

  public static final Transform3d COMP_BOT_LEFT_CAMERA =
      new Transform3d(
          -0.076,
          0.311,
          0.274,
          new Rotation3d(0, Units.degreesToRadians(-20), Units.degreesToRadians(90)));
  public static final Transform3d COMP_BOT_FRONT_CAMERA =
      new Transform3d(0.295, -0.288, 0.273, new Rotation3d(0, Units.degreesToRadians(-20), 0));
  public static final Transform3d COMP_BOT_RIGHT_CAMERA =
      new Transform3d(
          0.212,
          -0.371,
          0.273,
          new Rotation3d(0, Units.degreesToRadians(-20), Units.degreesToRadians(-90)));
  private final Field2d robotField;
  private final FieldObject2d rawVisionFieldObject;
  private final LoggedNetworkBoolean disableVision =
      new LoggedNetworkBoolean("disableVision", false);

  private static final String RAW_POSE_KEY_A = "vision/rawFieldPose3dA";
  private static final String RAW_POSE_KEY_B = "vision/rawFieldPose3dB";
  private static final String RAW_POSE_KEY_C = "vision/rawFieldPose3dC";
  private static final String[] RAW_POSE_KEYS = {RAW_POSE_KEY_A, RAW_POSE_KEY_B, RAW_POSE_KEY_C};

  /**
   * Per-camera processing state. This used to live inside LLCamera. It is derived from accepted
   * measurements (not from hardware).
   */
  private static class CameraState {
    double lastTimestampMT1 = 0;
    double lastTimestampMT2 = 0;
    Pose2d lastPoseMT1 = null;
    Pose2d lastPoseMT2 = null;
  }

  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final CameraState[] cameraStates;

  private double lastTimestampSeconds = 0;
  private Pose2d lastFieldPose = null;
  private CommandSwerveDrivetrain drivetrain;

  // Shared cooldown timestamps for all translation resets (off-field and defense).
  // Using a single timestamp prevents multiple cameras from both firing a reset
  // in the same loop cycle, and closes the latent bug where maybeResetToVision
  // could fire on every loop iteration when conditions were persistently met.
  private double lastResetTimestampMT1 = 0;
  private double lastResetTimestampMT2 = 0;

  private record VisionPoseTracking(ChassisSpeeds swerveSpeeds, Pose3d drivePose3d) {}

  private VisionPoseTracking visionPoseTracking;
  private ShowVisionOnField m_showVisionOnField;

  // Locked to 3 ios
  public VisionSubsystem(CommandSwerveDrivetrain drivetrain, VisionIO[] io) {
    this.drivetrain = drivetrain;
    this.io = io;
    inputs = new VisionIOInputsAutoLogged[io.length];
    cameraStates = new CameraState[io.length];
    for (int i = 0; i < io.length; i++) {
      inputs[i] = new VisionIOInputsAutoLogged();
      cameraStates[i] = new CameraState();
    }

    // TODO: Log this with Telemetry WPILib 2027 no support or workaround from advantage kit
    robotField = new Field2d();
    SmartDashboard.putData(robotField);
    rawVisionFieldObject = robotField.getObject("RawVision");

    Logger.recordOutput("vision/limelight-a/Last timestampMT1", 0.0);
    Logger.recordOutput("vision/limelight-b/Last timestampMT1", 0.0);
    Logger.recordOutput("vision/limelight-c/Last timestampMT1", 0.0);
    Logger.recordOutput("vision/limelight-a/Last timestampMT2", 0.0);
    Logger.recordOutput("vision/limelight-b/Last timestampMT2", 0.0);
    Logger.recordOutput("vision/limelight-c/Last timestampMT2", 0.0);
    Logger.recordOutput("vision/limelight-a/Num targets", 0);
    Logger.recordOutput("vision/limelight-b/Num targets", 0);
    Logger.recordOutput("vision/limelight-c/Num targets", 0);
    Logger.recordOutput("vision/limelight-a/time since last reading", 0.0);
    Logger.recordOutput("vision/limelight-b/time since last reading", 0.0);
    Logger.recordOutput("vision/limelight-c/time since last reading", 0.0);
  }

  @Override
  /** Must be called once per robot loop. */
  public void periodic() {

    // 1. Read + log inputs (or load them from the log in replay). This always runs, even when
    //    vision is disabled, so the log stays complete.
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs(VISION_TABLE + CAMERA_NAMES[i], inputs[i]);
    }

    // 2. Logic + outputs
    if (getDisableVision()) {
      for (String name : CAMERA_NAMES) {
        Logger.recordOutput("/vision/" + name + "/rejectReason", "vision-disabled");
        for (int i = 0; i < io.length; i++) {
          inputs[i].connected = false;
          inputs[i].fiducials = EMPTY_FIDUCIALS;
          inputs[i].poseObservations = EMPTY_POSES;
        }
      }
      return;
    }

    limelightaOnline = inputs[CAM_A].connected;
    limelightbOnline = inputs[CAM_B].connected;
    limelightcOnline = inputs[CAM_C].connected;

    visionPoseTracking =
        new VisionPoseTracking(drivetrain.inputs.Speeds, new Pose3d(drivetrain.inputs.Pose));

    // Compute defense state once per update cycle so all cameras see the same value.
    // isUnderDefense() uses lastFieldPose and visionPoseTracking, both of which are
    // set before any camera processes — this is intentional.
    boolean underDefense = isUnderDefense(visionPoseTracking);
    Logger.recordOutput("vision/underDefense", underDefense);

    processCamera(CAM_A, visionPoseTracking, underDefense, COMP_BOT_LEFT_CAMERA);
    processCamera(CAM_B, visionPoseTracking, underDefense, COMP_BOT_FRONT_CAMERA);
    processCamera(CAM_C, visionPoseTracking, underDefense, COMP_BOT_RIGHT_CAMERA);
    updateCameraView(visionPoseTracking);
  }

  private void processCamera(
      int cameraIndex,
      VisionPoseTracking visionPoseTracking,
      boolean underDefense,
      Transform3d cameraTransform3d) {
    VisionIOInputsAutoLogged cameraInputs = inputs[cameraIndex];
    if (!cameraInputs.connected) return;

    TagObservation[] fiducials = cameraInputs.fiducials;
    double maxAmbiguity = getMaxAmbiguity(fiducials);

    // Observations are processed MT1 then MT2.
    for (PoseObservation observation : cameraInputs.poseObservations) {
      processLimelight(
          observation,
          cameraIndex,
          maxAmbiguity,
          visionPoseTracking,
          fiducials,
          underDefense,
          cameraTransform3d);
    }
  }

  private void processLimelight(
      PoseObservation observation,
      int cameraIndex,
      double maxAmbiguity,
      VisionPoseTracking visionPoseTracking,
      TagObservation[] fiducials,
      boolean underDefense,
      Transform3d cameraTransform3d) {

    if (observation == null || observation.tagCount() <= 0) return;
    boolean visionReset = false;

    String cameraName = CAMERA_NAMES[cameraIndex] + "/";
    CameraState state = cameraStates[cameraIndex];
    boolean isMegaTag2 = observation.type() == PoseObservationType.MEGATAG_2;
    Pose3d pose3d = observation.pose();
    double timestamp = observation.timestamp();

    Logger.recordOutput(RAW_POSE_KEYS[cameraIndex] + (isMegaTag2 ? "_MT2" : "_MT1"), pose3d);

    Pose2d visionPose2d = pose3d.toPose2d();
    if (timestamp == (isMegaTag2 ? state.lastTimestampMT2 : state.lastTimestampMT1)) {
      publishDiagnostics(observation, visionPose2d, cameraIndex, "stale-timestamp", isMegaTag2);
      return;
    }

    if (!MathUtil.isNear(
            0,
            pose3d.getRotation().getX(),
            Units.degreesToRadians(VisionConstants.ROTATION_TOLERANCE))
        || !MathUtil.isNear(
            0,
            pose3d.getRotation().getY(),
            Units.degreesToRadians(VisionConstants.ROTATION_TOLERANCE))
        || (lastFieldPose != null && lastFieldPose.equals(visionPose2d))) {
      publishDiagnostics(
          observation, visionPose2d, cameraIndex, "impossible-rotation or height", isMegaTag2);
      return;
    }

    if (!isPoseOnField(visionPose2d)) {
      publishDiagnostics(observation, visionPose2d, cameraIndex, "off-field", isMegaTag2);
      return;
    }

    Pose2d lastVisionPose = isMegaTag2 ? state.lastPoseMT2 : state.lastPoseMT1;
    if (!isVelocityPlausible(
        visionPose2d,
        timestamp,
        lastVisionPose,
        isMegaTag2 ? state.lastTimestampMT2 : state.lastTimestampMT1,
        underDefense)) {
      publishDiagnostics(
          observation, visionPose2d, cameraIndex, "velocity-implausible", isMegaTag2);
      return;
    }

    double spread = getMultiTagSpread(fiducials, pose3d, AllianceUtils.FIELD_LAYOUT);
    if (spread > VisionConstants.SPREAD_REJECT) {
      Logger.recordOutput("vision/" + cameraName + "tagSpread", spread);
      publishDiagnostics(
          observation, visionPose2d, cameraIndex, "inter-tag-inconsistent", isMegaTag2);
      return;
    }

    double avgTagDist = observation.averageTagDistance();
    Matrix<N3, N1> stdDevs;
    if (isMegaTag2) {
      stdDevs =
          getEstimationStdDevsLimelightMT2(
              avgTagDist, observation.tagCount(), maxAmbiguity, fiducials, cameraName);
    } else {
      stdDevs =
          getEstimationStdDevsLimelightMT1(
              avgTagDist,
              observation.tagCount(),
              maxAmbiguity,
              fiducials,
              cameraName,
              visionPoseTracking.drivePose3d,
              cameraTransform3d);
    }

    if (stdDevs.get(0, 0) >= Double.MAX_VALUE) {
      publishDiagnostics(observation, visionPose2d, cameraIndex, "ambiguity-or-range", isMegaTag2);
      return;
    }

    if (underDefense) {
      stdDevs = stdDevs.times(DEFENSE_STD_DEV_SCALE.get());
    }

    if (spread > VisionConstants.SPREAD_INFLATE_START) {
      double spreadInflation = Math.pow(spread / VisionConstants.SPREAD_INFLATE_START, 2.0);
      stdDevs = stdDevs.times(spreadInflation);
    }

    if (m_showVisionOnField != null) {
      m_showVisionOnField.showPointInTimeVisionEstimate(
          ShowVisionOnField.FieldType.SIMULATION_FIELD,
          cameraName,
          isMegaTag2,
          java.util.Optional.of(pose3d.toPose2d()));
    }

    visionReset =
        maybeResetToVision(
            visionPose2d,
            maxAmbiguity,
            observation.tagCount(),
            spread,
            cameraName,
            underDefense,
            observation.type().equals(PoseObservationType.MEGATAG_2));

    drivetrain.addVisionMeasurement(visionPose2d, Utils.fpgaToCurrentTime(timestamp), stdDevs);
    robotField.setRobotPose(drivetrain.inputs.Pose);

    if (isMegaTag2) {
      state.lastPoseMT2 = visionPose2d;
      state.lastTimestampMT2 = timestamp;
    } else {
      state.lastPoseMT1 = visionPose2d;
      state.lastTimestampMT1 = timestamp;
    }

    if (timestamp >= lastTimestampSeconds) {
      Logger.recordOutput("vision/fieldPose3d", pose3d);
      lastFieldPose = visionPose2d;
      rawVisionFieldObject.setPose(lastFieldPose);
      lastTimestampSeconds = timestamp;
    }

    Logger.recordOutput("vision/" + cameraName + "tagSpread", spread);
    if (!visionReset) {
      publishDiagnostics(observation, visionPose2d, cameraIndex, "none", isMegaTag2);
    }
  }

  private boolean isUnderDefense(VisionPoseTracking visionPoseTracking) {
    if (visionPoseTracking == null) return false;
    ChassisSpeeds speeds = visionPoseTracking.swerveSpeeds;

    double omega = Math.abs(speeds.omegaRadiansPerSecond);
    double wheelSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    boolean likelySpun =
        omega > VisionConstants.DEFENSE_SPIN_OMEGA
            && wheelSpeed < VisionConstants.DEFENSE_SPIN_MAX_TRANSLATION;

    boolean positionDiverged = false;
    if (lastFieldPose != null) {
      double timeSinceVision = now() - lastTimestampSeconds;
      Pose2d drivePose = visionPoseTracking.drivePose3d.toPose2d();
      double disagreement = lastFieldPose.getTranslation().getDistance(drivePose.getTranslation());
      double expectedDrift =
          VisionConstants.DEFENSE_DRIFT_RATE * timeSinceVision
              + VisionConstants.DEFENSE_DIVERGE_BASE;
      positionDiverged = disagreement > expectedDrift;
    }

    return likelySpun || positionDiverged;
  }

  /**
   * Replay-safe replacement for Timer.getFPGATimestamp(). Logger.getTimestamp() returns
   * microseconds and follows the logged clock during replay.
   */
  private static double now() {
    return Logger.getTimestamp() / 1.0e6;
  }

  /**
   * Returns true if the pose is within the field boundary plus margin. FIELD_X_MAX and FIELD_Y_MAX
   * already include FIELD_MARGIN on the positive side.
   */
  private boolean isPoseOnField(Pose2d pose) {
    return pose.getX() >= -VisionConstants.FIELD_MARGIN
        && pose.getX() <= VisionConstants.FIELD_X_MAX
        && pose.getY() >= -VisionConstants.FIELD_MARGIN
        && pose.getY() <= VisionConstants.FIELD_Y_MAX;
  }

  /**
   * Vision-to-vision velocity plausibility check. Uses per-camera, per-solve-mode last accepted
   * pose — not odometry. Speed limit is widened under defense contact.
   */
  private boolean isVelocityPlausible(
      Pose2d newPose,
      double newTimestamp,
      Pose2d lastPose,
      double lastTimestamp,
      boolean underDefense) {
    if (lastPose == null) return true;
    double dt = newTimestamp - lastTimestamp;
    if (dt <= 0 || dt > 1.0) return true;
    double dist = newPose.getTranslation().getDistance(lastPose.getTranslation());
    double impliedSpeed = dist / dt;
    double limit =
        underDefense
            ? VisionConstants.MAX_VISION_IMPLIED_SPEED_DEFENSE
            : VisionConstants.MAX_VISION_IMPLIED_SPEED;
    return impliedSpeed < limit;
  }

  /**
   * RMS spread of per-tag independent distance estimates vs the reported pose.
   *
   * <p>Both sides are full 3D distances: distancePerPose = 3D Euclidean from reported robot origin
   * (Z=0) to tag (Z=tagHeight) rf.distToRobot() = 3D distance reported by Limelight from robot
   * origin to tag
   *
   * <p>This makes both sides consistent. No camera height constant needed because distToRobot is
   * already robot-origin referenced (Limelight applies the robot-to-camera transform internally).
   *
   * <p>Returns 0.0 for single-tag observations (nothing to compare against). Returns
   * SPREAD_REJECT+1 if any tag ID is unknown (immediate hard reject).
   */
  private double getMultiTagSpread(
      TagObservation[] fiducials, Pose3d reportedPose, AprilTagFieldLayout aprilTagFieldLayout) {
    if (aprilTagFieldLayout == null || fiducials == null || fiducials.length < 2) return 0.0;

    double sumSqErr = 0;
    int count = 0;
    for (TagObservation rf : fiducials) {
      var tagPoseOpt = aprilTagFieldLayout.getTagPose(rf.id());
      if (tagPoseOpt.isEmpty()) {
        // Unknown tag ID — could be a misread. Reject the whole observation.
        return VisionConstants.SPREAD_REJECT + 1.0;
      }
      double distancePerPose =
          reportedPose
              .getTranslation()
              .getDistance(tagPoseOpt.get().getTranslation()); // what the pose says
      double err = distancePerPose - rf.distToRobot();
      sumSqErr += err * err;
      count++;
    }
    if (count == 0) return 0.0;
    return Math.sqrt(sumSqErr / count);
  }

  /**
   * Computes the maximum pairwise angular separation (radians) between any two visible tags, as
   * seen from the robot's current odometry pose in the field frame.
   *
   * <p>This is the geometric quantity that actually constrains the MT1 PnP solve. Two tags close
   * together in field space subtend a small angle regardless of distance — the solver cannot
   * distinguish X from Y error well in that configuration (ill-conditioned). Two tags with a wide
   * angular baseline give the solver independent depth and lateral constraints.
   *
   * <p>We use max pairwise separation rather than RMS because the best-conditioned pair dominates
   * solver quality — one well-separated pair makes the whole solve tractable.
   *
   * <p>Falls back gracefully: returns MIN_ANGULAR_BASELINE for single-tag or collinear observations
   * rather than zero, so the std dev formula doesn't blow up.
   *
   * @param fiducials visible tags from Limelight
   * @param robotPose current odometry pose (used as proxy for robot position)
   * @param layout field layout for tag 3D positions
   * @return maximum angular baseline in radians, floored at MIN_ANGULAR_BASELINE
   */
  private double computeAngularBaseline(
      TagObservation[] fiducials,
      Pose3d robotPose,
      AprilTagFieldLayout layout,
      String cameraName,
      Transform3d cameraTransform3d) {
    if (fiducials == null || fiducials.length < 2 || layout == null) {
      return MIN_ANGULAR_BASELINE;
    }

    // Pre-fetch valid tag poses to avoid redundant lookups and handle potential nulls
    Pose3d[] validPoses = new Pose3d[fiducials.length];
    int validCount = 0;
    for (TagObservation tag : fiducials) {
      if (tag == null) continue;
      var opt = layout.getTagPose(tag.id());
      if (opt.isPresent()) validPoses[validCount++] = opt.get();
    }

    if (validCount < 2) {
      return MIN_ANGULAR_BASELINE;
    }

    double maxAngularSep = 0.0;
    Pose3d cameraPose = robotPose.transformBy(cameraTransform3d);
    for (int i = 0; i < validCount; i++) {
      double dix = validPoses[i].getX() - cameraPose.getX();
      double diy = validPoses[i].getY() - cameraPose.getY();
      double magI = Math.hypot(dix, diy);
      if (magI < 0.01) continue;

      for (int j = i + 1; j < validCount; j++) {
        double djx = validPoses[j].getX() - cameraPose.getX();
        double djy = validPoses[j].getY() - cameraPose.getY();
        double magJ = Math.hypot(djx, djy);
        if (magJ < 0.01) continue;

        // Dot product gives cos(angle between vectors).
        double cosTheta = (dix * djx + diy * djy) / (magI * magJ);
        double angularSep = Math.acos(Math.max(-1.0, Math.min(1.0, cosTheta)));
        maxAngularSep = Math.max(maxAngularSep, angularSep);
      }
    }

    Logger.recordOutput("/vision/" + cameraName + "/angularBaselineRad", maxAngularSep);
    return Math.max(maxAngularSep, MIN_ANGULAR_BASELINE);
  }

  /**
   * Resets translation when either: (a) odometry has walked off the field and vision passes a basic
   * trust bar, or (b) the robot is under defense, vision is high-confidence, and odometry has
   * drifted beyond DEFENSE_RESET_DISAGREEMENT meters.
   *
   * <p>A shared cooldown (RESET_COOLDOWN) prevents both paths from firing more than once per 0.5 s,
   * closing the latent bug where this could trigger every loop cycle and preventing multi-camera
   * thrashing under defense contact.
   *
   * <p>Heading is always preserved — resetTranslation avoids fighting the gyro.
   */
  private boolean maybeResetToVision(
      Pose2d visionPose,
      double maxAmbiguity,
      int tagCount,
      double spread,
      String cameraName,
      boolean underDefense,
      boolean isMegaTag2) {

    double now = Timer.getFPGATimestamp();
    if (now - lastResetTimestampMT2 < VisionConstants.RESET_COOLDOWN && isMegaTag2
        || now - lastResetTimestampMT1 < VisionConstants.RESET_COOLDOWN && !isMegaTag2)
      return false;

    Pose2d odomPose = drivetrain.getState().Pose;
    boolean visionTrusted =
        maxAmbiguity < VisionConstants.RESET_MAX_AMBIGUITY
            && tagCount >= VisionConstants.RESET_MIN_TAGS
            && isPoseOnField(visionPose);

    // (a) Original behavior — odometry walked off field
    if (!isPoseOnField(odomPose) && visionTrusted) {
      drivetrain.resetTranslation(visionPose.getTranslation());
      if (isMegaTag2) {
        lastResetTimestampMT2 = now;
      } else {
        lastResetTimestampMT1 = now;
      }
      Logger.recordOutput("vision/" + cameraName + "/rejectReason", "odometry-reset");
      return true;
    }

    // (b) Defense behavior — high-confidence vision disagrees with drifted odometry.
    // Thresholds are intentionally tighter than the normal bar: a hard snap to a
    // bad reading mid-match is worse than temporarily drifted odometry.
    if (underDefense) {
      boolean visionHighConfidence =
          maxAmbiguity < VisionConstants.DEFENSE_RESET_MAX_AMBIGUITY
              && tagCount >= VisionConstants.DEFENSE_RESET_MIN_TAGS
              && spread < VisionConstants.DEFENSE_RESET_MAX_SPREAD
              && isPoseOnField(visionPose);

      if (visionHighConfidence) {
        double disagreement = odomPose.getTranslation().getDistance(visionPose.getTranslation());
        if (disagreement > VisionConstants.DEFENSE_RESET_DISAGREEMENT) {
          drivetrain.resetTranslation(visionPose.getTranslation());
          if (isMegaTag2) {
            lastResetTimestampMT2 = now;
          } else {
            lastResetTimestampMT1 = now;
          }
          Logger.recordOutput("/vision/" + cameraName + "/rejectReason", "odometry-reset-defense");
          Logger.recordOutput("/vision/" + cameraName + "/defenseResetDisagreement", disagreement);
          return true;
        }
      }
    }
    return false;
  }

  // Std dev computation — MT1
  private Matrix<N3, N1> getEstimationStdDevsLimelightMT1(
      double avgTagDist,
      int numOfTags,
      double maxAmbiguity,
      TagObservation[] fiducials,
      String cameraName,
      Pose3d drivePose,
      Transform3d cameraTransform3d) {

    if (maxAmbiguity >= VisionConstants.MAX_AMBIGUITY) {
      return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    }
    if (numOfTags == 1 && avgTagDist > VisionConstants.MAX_DISTANCE_MT1) {
      return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    }

    double ambiguityInflation = 1.0 / Math.pow(1.0 - maxAmbiguity, 2.0);

    // Angular baseline replaces the harmonic distance sum. For a single tag there
    // is no baseline to compute, so the floor (MIN_ANGULAR_BASELINE) applies and
    // the formula degrades gracefully to a pure distance model.
    double angularBaseline =
        computeAngularBaseline(
            fiducials, drivePose, AllianceUtils.FIELD_LAYOUT, cameraName, cameraTransform3d);

    // dist / angularBaseline is the PnP condition number proxy.
    // A_XY_MT1 is the pixel noise scale factor (tunable per camera quality).
    // MT1_ROTATION_PENALTY accounts for rotation uncertainty bleeding into translation
    // in the full 6DOF solve (absent in MT2 since heading comes from the gyro).
    double xy =
        A_XY_MT1.get()
            * (avgTagDist / angularBaseline)
            * ambiguityInflation
            * MT1_ROTATION_PENALTY.get();

    double theta =
        (numOfTags == 1)
            ? Double.MAX_VALUE
            : VisionConstants.STD_DEVS_MT1_THETA * ambiguityInflation;

    Logger.recordOutput("vision/" + cameraName + " MT1 STD xy", xy);
    Logger.recordOutput("vision/" + cameraName + " MT1 STD theta", theta);
    return VecBuilder.fill(xy, xy, theta);
  }

  /**
   * Std dev computation for MT2 (gyro-locked heading, translation-only solve).
   *
   * <p>the harmonic sum correctly encodes both tag count and per-tag distance, and the empirically
   * tuned P_XY exponent was validated on real hardware. Angular baseline is not used here because
   * the heading is pinned by the gyro, removing the rotation dimension from the solve.
   */
  private Matrix<N3, N1> getEstimationStdDevsLimelightMT2(
      double avgTagDist,
      int numOfTags,
      double maxAmbiguity,
      TagObservation[] fiducials,
      String cameraName) {

    if (maxAmbiguity >= VisionConstants.MAX_AMBIGUITY) {
      return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    }
    if (numOfTags == 1 && avgTagDist > VisionConstants.MAX_DISTANCE_MT2) {
      return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    }

    double ambiguityInflation = 1.0 / Math.pow(1.0 - maxAmbiguity, 2.0);
    double harmonicSum = computeHarmonicSum(fiducials);
    if (harmonicSum <= 0) harmonicSum = 1.0 / (avgTagDist * avgTagDist + 1e-6);

    double xy =
        A_XY_MT2.get()
            * Math.pow(avgTagDist, P_XY.get())
            / Math.sqrt(harmonicSum)
            * ambiguityInflation;

    Logger.recordOutput("vision/" + cameraName + " MT2 STD xy", xy);
    // θ = MAX_VALUE: heading comes from gyro, not vision
    return VecBuilder.fill(xy, xy, Double.MAX_VALUE);
  }

  private double computeHarmonicSum(TagObservation[] fiducials) {
    if (fiducials == null || fiducials.length == 0) return 0.0;
    double sum = 0.0;
    for (TagObservation rf : fiducials) {
      double dist = rf.distToRobot() > 0.01 ? rf.distToRobot() : rf.distToCamera();
      if (dist > 0.01) sum += 1.0 / (dist * dist);
    }
    return sum;
  }

  /**
   * Returns the maximum ambiguity across all visible fiducials. Gating on max (not average) is
   * correct: one bad tag in a multi-tag solve poisons the whole observation regardless of how good
   * the other tags are.
   */
  public double getMaxAmbiguity(TagObservation[] fiducials) {
    if (fiducials == null || fiducials.length == 0) return 0;
    double max = 0;
    for (TagObservation rf : fiducials) max = Math.max(max, rf.ambiguity());
    return max;
  }

  private void publishDiagnostics(
      PoseObservation observation,
      Pose2d visionPose2d,
      int cameraIndex,
      String rejectionReason,
      boolean isMT2) {
    if (observation.timestamp() >= lastTimestampSeconds) {
      String cameraName = CAMERA_NAMES[cameraIndex] + "/";
      Logger.recordOutput("vision/" + cameraName + "rejectReason", rejectionReason);
      Logger.recordOutput(
          "vision/" + cameraName + "visionError",
          getVisionPoseError(visionPose2d, observation.timestamp()));
      if (isMT2) {
        Logger.recordOutput(
            "vision/" + cameraName + "Last timestampMT2",
            cameraStates[cameraIndex].lastTimestampMT2);
      } else {
        Logger.recordOutput(
            "vision/" + cameraName + "Last timestampMT1",
            cameraStates[cameraIndex].lastTimestampMT1);
      }
      Logger.recordOutput("vision/" + cameraName + "Num targets", observation.tagCount());
    }
  }

  public int getNumTargets() {

    return inputs[CAM_A].fiducials.length
        + inputs[CAM_B].fiducials.length
        + inputs[CAM_C].fiducials.length;
  }

  public double getLastTimestampSeconds() {
    return lastTimestampSeconds;
  }

  public boolean getDisableVision() {
    return disableVision.get();
  }

  public Pose2d getLastVisionPose2d() {
    return lastFieldPose;
  }

  public double getTimeSinceLastReading() {
    return now() - lastTimestampSeconds;
  }

  public double getDistanceToTargetViaPoseEstimation(Pose2d yourPose, Pose2d targetPose) {
    if (yourPose == null || targetPose == null) return 0;
    double distance =
        Math.hypot(targetPose.getX() - yourPose.getX(), targetPose.getY() - yourPose.getY());
    return (double) Math.round(distance * 1000) / 1000;
  }

  private void updateCameraView(VisionPoseTracking visionPoseTracking) {
    if (visionPoseTracking != null && visionPoseTracking.drivePose3d != null) {
      Logger.recordOutput(
          "vision/compBotLeftCameraView",
          visionPoseTracking.drivePose3d.transformBy(COMP_BOT_LEFT_CAMERA));
      Logger.recordOutput(
          "vision/compBotFrontCameraView",
          visionPoseTracking.drivePose3d.transformBy(COMP_BOT_FRONT_CAMERA));
      Logger.recordOutput(
          "vision/compBotRightCameraView",
          visionPoseTracking.drivePose3d.transformBy(COMP_BOT_RIGHT_CAMERA));
    }
  }

  private double getVisionPoseError(Pose2d visionPose2d, double timestampSeconds) {
    if (drivetrain == null) return 0;
    var historicPose = drivetrain.samplePoseAt(Utils.fpgaToCurrentTime(timestampSeconds));
    return historicPose
        .map(pose2d -> getDistanceToTargetViaPoseEstimation(pose2d, visionPose2d))
        .orElse(0.0);
  }

  public void setShowVisionOnField(ShowVisionOnField m_showVisionOnField) {
    this.m_showVisionOnField = m_showVisionOnField;
  }
}
