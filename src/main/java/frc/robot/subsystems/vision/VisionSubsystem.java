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
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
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

/**
 * Fuses Limelight MegaTag1/MegaTag2 observations into the drivetrain pose estimator.
 *
 * <p>Pipeline per new frame: stale/sanity gates -> quality gates -> odometry residual (sampled AT
 * the frame timestamp, before the measurement is applied) -> std dev model (distance, baseline,
 * viewing angle, spread, motion, innovation) -> corroborated reset or addVisionMeasurement.
 */
public class VisionSubsystem extends SubsystemBase {

  private static final String[] CAMERA_NAMES = {
    Hardware.LIMELIGHT_A, Hardware.LIMELIGHT_B, Hardware.LIMELIGHT_C
  };
  private static final int NUM_CAMS = 3;
  private static final int CAM_A = 0;
  private static final int CAM_B = 1;
  private static final int CAM_C = 2;
  private static final int MT1 = 0;
  private static final int MT2 = 1;

  private static final TagObservation[] NO_TAGS = new TagObservation[0];
  private static final PoseObservation[] NO_POSES = new PoseObservation[0];

  public boolean limelightaOnline = false;
  public boolean limelightbOnline = false;
  public boolean limelightcOnline = false;

  private static final String VISION_TABLE = "vision/";

  // ---------------------------------------------------------------- tunables
  private static LoggedNetworkNumber A_XY_MT2 =
      new LoggedNetworkNumber("Tuning/vision/A_XY_MT2", 0.07);
  private static LoggedNetworkNumber A_XY_MT1 =
      new LoggedNetworkNumber("Tuning/vision/A_XY_MT1", 0.09);
  private static LoggedNetworkNumber P_XY = new LoggedNetworkNumber("Tuning/vision/P_XY", 1.4);
  private static LoggedNetworkNumber MT1_ROTATION_PENALTY =
      new LoggedNetworkNumber("Tuning/vision/mt1RotationPenalty", 1.3);
  private static LoggedNetworkNumber DEFENSE_STD_DEV_SCALE =
      new LoggedNetworkNumber("Tuning/vision/defenseStdDevScale", 0.5);

  // Effective timing jitter between camera timestamp and odometry (seconds). Turns speed into
  // position error: sigma_motion = (v + w * cameraRadius) * jitter. Calibrate with the
  // residual-vs-speed plots from your logs.
  private static LoggedNetworkNumber LATENCY_JITTER_SEC =
      new LoggedNetworkNumber("Tuning/vision/latencyJitterSec", 0.015);

  // Expected Limelight "ta" (percent of image) * distance^2 for a tag viewed head-on.
  // CALIBRATE: log ta*distToCamera^2 over a drive and use roughly its 95th percentile.
  // Too low = no viewing-angle penalty. Too high = uniform inflation.
  private static LoggedNetworkNumber TAG_AREA_K =
      new LoggedNetworkNumber("Tuning/vision/tagAreaK", 2.5);

  // Smoothed odometry-vs-vision residual (m) above which we assume odometry is being corrupted.
  private static LoggedNetworkNumber DEFENSE_RESIDUAL_ENTER =
      new LoggedNetworkNumber("Tuning/vision/defenseResidualEnter", 0.25);

  private static class VisionConstants {
    // MT1 theta base std and the condition number (dist / baseline) at which it starts growing.
    private static final double STD_DEVS_MT1_THETA = Math.PI / 60;
    private static final double THETA_CONDITION_REF = 15.0;

    // Floor for the angular baseline proxy (tagSpan / avgDist, radians).
    private static final double MIN_ANGULAR_BASELINE = 0.05;

    // Ambiguity is a single-tag PnP concept; only gate on it when tagCount == 1.
    private static final double MAX_AMBIGUITY_SINGLE = 0.25;

    // Range gates
    private static final double MAX_DISTANCE_MT2_SINGLE = 5.0;
    private static final double MAX_DISTANCE_MT2_MULTI = 7.0;
    private static final double MAX_DISTANCE_MT1_MULTI = 4.5;

    // Pose sanity
    private static final double ROTATION_TOLERANCE = 12.0; // degrees (roll/pitch)
    private static final double Z_TOLERANCE = 0.5; // meters

    // Angular rate gates (rad/s). Hard reject matches Limelight's own 720 deg/s example.
    // Tighten from your residual-vs-omega data.
    private static final double MAX_OMEGA_REJECT = Math.toRadians(720);
    private static final double BLUR_SOFT_OMEGA = 6.0;

    // Field boundary: robot center cannot be outside the walls
    private static final double FIELD_MARGIN = 0.2;
    private static final double ODOM_FIELD_MARGIN = 0.5;

    // Vision-to-vision plausibility
    private static final double MAX_VISION_IMPLIED_SPEED = 7.0;
    private static final double MAX_VISION_IMPLIED_SPEED_DEFENSE = 12.0;

    // Inter-tag consistency
    private static final double SPREAD_REJECT = 0.50;
    private static final double SPREAD_INFLATE_START = 0.10;

    // MT1 heading vs odometry heading at the frame time. Larger = distrust MT1 theta.
    private static final double MT1_HEADING_REJECT = Math.toRadians(20);

    // Innovation (vision vs odometry AT FRAME TIME)
    private static final double INNOVATION_SOFT = 0.5; // inflate std beyond this
    private static final double INNOVATION_HARD = 1.5; // needs corroboration
    private static final double INNOVATION_HARD_DEFENSE = 2.5;
    private static final double CORROBORATION_MAX_AGE = 0.5; // s
    private static final double CORROBORATION_AGREE = 0.25; // m, compared as odometry-error offsets

    // Single-camera recovery: when no other camera has contributed recently, one camera may
    // confirm itself, but only with a longer streak of high-confidence agreeing frames.
    private static final double SINGLE_SOURCE_WINDOW =
        0.5; // s without another camera's accepted frame
    private static final int SINGLE_CAM_MIN_FRAMES = 3;
    private static final double SINGLE_CAM_MIN_SPAN = 0.10; // s between first and latest frame

    // Cross-camera agreement
    private static final double CROSS_CAM_WINDOW = 0.05; // s
    private static final double CROSS_CAM_BASE = 0.3; // m (plus speed * dt)
    private static final double CROSS_CAM_INFLATION = 2.0;

    // Enabled + stationary: odometry isn't drifting, so don't let vision jitter the pose.
    private static final double STATIONARY_SPEED = 0.05;
    private static final double STATIONARY_INFLATION = 2.0;

    // MT1/MT2 from the same image differ by well under a frame period
    private static final double PAIR_TOLERANCE = 0.005; // s

    // Reset trust bars
    private static final double RESET_MAX_AMBIGUITY = 0.15;
    private static final int RESET_MIN_TAGS = 2;
    private static final double HIGH_CONF_MAX_DIST = 4.0;
    private static final double RESET_COOLDOWN = 0.5; // s, shared by every reset path

    // Defense detection
    private static final double DEFENSE_SPIN_OMEGA = 2.5; // rad/s
    private static final double DEFENSE_SPIN_MAX_TRANSLATION = 1.0; // m/s
    private static final double RESIDUAL_EMA_ALPHA = 0.3;
    private static final double RESIDUAL_VALID_WINDOW = 0.5; // s without trusted frames -> ignore
    private static final double DEFENSE_RESIDUAL_EXIT_RATIO = 0.5; // hysteresis

    // Defense hard reset (high confidence only)
    private static final double DEFENSE_RESET_DISAGREEMENT = 0.4; // m
    private static final double DEFENSE_RESET_MAX_SPREAD = 0.10;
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

  private static final Transform3d[] CAMERA_TRANSFORMS = {
    COMP_BOT_LEFT_CAMERA, COMP_BOT_FRONT_CAMERA, COMP_BOT_RIGHT_CAMERA
  };

  // Distance from robot center to each camera (for the rotation -> translation motion term).
  private static final double[] CAMERA_RADIUS = {
    Math.hypot(COMP_BOT_LEFT_CAMERA.getX(), COMP_BOT_LEFT_CAMERA.getY()),
    Math.hypot(COMP_BOT_FRONT_CAMERA.getX(), COMP_BOT_FRONT_CAMERA.getY()),
    Math.hypot(COMP_BOT_RIGHT_CAMERA.getX(), COMP_BOT_RIGHT_CAMERA.getY())
  };

  // Precomputed log keys (no string building in the loop).
  // Split per-mode log keys (matching KEY_LAST_TS and RAW_POSE_KEYS)
  private static final String[][] KEY_REJECT = {keys("rejectReasonMT1"), keys("rejectReasonMT2")};
  private static final String[] KEY_RESIDUAL = keys("visionError");
  private static final String[] KEY_SPREAD = keys("tagSpread");
  private static final String[] KEY_NUM_TAGS = keys("Num targets");
  private static final String[] KEY_XY_STD = keys("xyStd");
  private static final String[] KEY_HEADING_ERR = keys("mt1HeadingErrDeg");
  private static final String[] KEY_CROSS_CAM = keys("crossCamDisagree");
  private static final String[][] KEY_LAST_TS = {
    keys("Last timestampMT1"), keys("Last timestampMT2")
  };
  private static final String[][] RAW_POSE_KEYS = {
    keys("rawFieldPose3d_MT1"), keys("rawFieldPose3d_MT2")
  };

  private static String[] keys(String suffix) {
    String[] k = new String[CAMERA_NAMES.length];
    for (int i = 0; i < k.length; i++) k[i] = VISION_TABLE + CAMERA_NAMES[i] + "/" + suffix;
    return k;
  }

  private final Field2d robotField;
  private final FieldObject2d rawVisionFieldObject;
  private final LoggedNetworkBoolean disableVision =
      new LoggedNetworkBoolean("disableVision", false);

  /** Per-camera, per-solve-mode processing state (derived from measurements). */
  private static final class CameraState {
    final double[] lastSeenTs = new double[2];
    final Pose2d[] lastPose = new Pose2d[2];
    final double[] lastPoseTs = new double[2];
    final double[] lastAcceptedTs = new double[2];
    Pose2d lastAcceptedPose = null; // any mode, for cross-camera agreement
    double lastAcceptedAnyTs = 0;
  }

  /** Everything we learn about one observation before deciding what to do with it. */
  private static final class Candidate {
    PoseObservation obs;
    boolean mt2;
    Pose2d pose;
    Pose2d odomAtFrame; // null if the estimator has no sample at that time
    boolean hasResidual;
    double residual;
    double spread;
    double maxAmbiguity;
    double xyStd;
    double thetaStd = Double.MAX_VALUE;
    boolean trustedForDefense;
    boolean visionTrusted; // basic bar used for the off-field reset
    boolean highConfidence; // strict bar used for defense / corroborated camera resets
    boolean largeInnovation;
    String reject = null; // non-null = rejected
    String note = null; // accepted, with a note (e.g. a reset reason)
  }

  private final VisionIO[] io;
  private final VisionIOInputsAutoLogged[] inputs;
  private final CameraState[] cameraStates;
  private final CommandSwerveDrivetrain drivetrain;
  private ShowVisionOnField m_showVisionOnField;

  // Last accepted measurement (any camera, any mode)
  private double lastTimestampSeconds = 0;
  private Pose2d lastFieldPose = null;

  // Per-loop context
  private Pose2d odomNow = new Pose2d();
  private double speed = 0; // m/s (wheel-derived; swap in an IMU-based value if you have it)
  private double omega = 0; // rad/s, absolute (same note: prefer the Pigeon2 yaw rate)

  // Defense detection state
  private double residualEma = 0;
  private double lastResidualTime = 0;
  private int residualSamples = 0;
  private boolean residualLatched = false;

  // Shared reset state
  private double lastResetTime = 0;

  // Corroboration buffer for large-innovation frames
  private boolean pendingValid = false;
  private Translation2d pendingOffset = null; // vision - odometry-at-frame (the implied odom error)
  private double pendingTs = 0;
  private double pendingFirstTs = 0;
  private int pendingCam = -1;
  private int pendingCount = 0;

  private int loopCount = 0;

  // Locked to 3 ios
  public VisionSubsystem(CommandSwerveDrivetrain drivetrain, VisionIO[] io) {
    if (io.length != NUM_CAMS) {
      throw new IllegalArgumentException("VisionSubsystem expects exactly " + NUM_CAMS + " IOs");
    }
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
  }

  @Override
  public void periodic() {
    // 1. Read + log inputs (or load them from the log in replay). Always runs.
    for (int i = 0; i < io.length; i++) {
      io[i].updateInputs(inputs[i]);
      Logger.processInputs(VISION_TABLE + CAMERA_NAMES[i], inputs[i]);
    }

    // 2. Logic + outputs
    if (getDisableVision()) {
      for (int i = 0; i < io.length; i++) {

        Logger.recordOutput(KEY_REJECT[MT1][i], "vision-disabled");
        Logger.recordOutput(KEY_REJECT[MT2][i], "vision-disabled");
        inputs[i].connected = false;
        inputs[i].mt1Tags = NO_TAGS;
        inputs[i].mt2Tags = NO_TAGS;
        inputs[i].poseObservations = NO_POSES;
      }
      limelightaOnline = false;
      limelightbOnline = false;
      limelightcOnline = false;
      return;
    }

    limelightaOnline = inputs[CAM_A].connected;
    limelightbOnline = inputs[CAM_B].connected;
    limelightcOnline = inputs[CAM_C].connected;

    odomNow = drivetrain.inputs.Pose;
    ChassisSpeeds speeds = drivetrain.inputs.Speeds;
    speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    omega = Math.abs(speeds.omegaRadiansPerSecond);

    // Computed once so every camera sees the same value this cycle.
    boolean underDefense = computeUnderDefense();
    Logger.recordOutput("vision/underDefense", underDefense);
    Logger.recordOutput("vision/residualEma", residualEma);

    for (int i = 0; i < NUM_CAMS; i++) processCamera(i, underDefense);

    if ((loopCount++ % 5) == 0) updateCameraView();
  }

  // ------------------------------------------------------------------ per camera

  private void processCamera(int cam, boolean underDefense) {
    VisionIOInputsAutoLogged in = inputs[cam];
    if (!in.connected) return;

    PoseObservation mt1 = null;
    PoseObservation mt2 = null;
    for (PoseObservation o : in.poseObservations) {
      if (o == null || o.tagCount() <= 0) continue;
      if (o.type() == PoseObservationType.MEGATAG_2) mt2 = o;
      else mt1 = o;
    }

    Candidate c1 = mt1 != null ? evaluate(cam, mt1, in.mt1Tags, underDefense) : null;
    Candidate c2 = mt2 != null ? evaluate(cam, mt2, in.mt2Tags, underDefense) : null;

    // MT1 and MT2 from the same image are NOT independent. Fuse them into one measurement:
    // translation from MT2 (gyro-locked, better), heading from MT1 (only when it passed).
    if (c1 != null
        && c2 != null
        && c1.reject == null
        && c2.reject == null
        && Math.abs(mt1.timestamp() - mt2.timestamp()) < VisionConstants.PAIR_TOLERANCE) {
      if (c1.thetaStd < Double.MAX_VALUE) {
        c2.pose = new Pose2d(c2.pose.getTranslation(), c1.pose.getRotation());
        c2.thetaStd = c1.thetaStd;
      }
      CameraState st = cameraStates[cam];
      st.lastPose[MT1] = c1.pose;
      st.lastPoseTs[MT1] = c1.obs.timestamp();
      st.lastAcceptedTs[MT1] = c1.obs.timestamp();

      c1.reject = "fused-into-mt2";
      publish(cam, c1);
      commit(cam, c2, underDefense);
      return;
    }

    if (c1 != null) commit(cam, c1, underDefense);
    if (c2 != null) commit(cam, c2, underDefense);
  }

  // ------------------------------------------------------------------ evaluation

  private Candidate evaluate(
      int cam, PoseObservation obs, TagObservation[] tags, boolean underDefense) {
    Candidate c = new Candidate();
    c.obs = obs;
    c.mt2 = obs.type() == PoseObservationType.MEGATAG_2;
    int mode = c.mt2 ? MT2 : MT1;
    Pose3d pose3d = obs.pose();
    c.pose = pose3d.toPose2d();
    double ts = obs.timestamp();
    CameraState st = cameraStates[cam];

    Logger.recordOutput(RAW_POSE_KEYS[mode][cam], pose3d);

    // ---- cheap gates
    if (ts <= st.lastSeenTs[mode]) {
      c.reject = "stale-timestamp";
      return c;
    }
    st.lastSeenTs[mode] = ts;

    if (tags == null || tags.length == 0) {
      c.reject = "no-tag-data";
      return c;
    }
    if (!c.mt2 && obs.tagCount() < 2) {
      c.reject = "mt1-single-tag"; // the old formula gave these ~3 m std anyway
      return c;
    }
    if (ts < lastResetTime) {
      c.reject = "pre-reset-frame"; // captured before the last reset; the estimator history is gone
      return c;
    }
    if (omega > VisionConstants.MAX_OMEGA_REJECT) {
      c.reject = "spinning too fast";
      return c;
    }
    if (!MathUtil.isNear(
            0,
            pose3d.getRotation().getX(),
            Units.degreesToRadians(VisionConstants.ROTATION_TOLERANCE))
        || !MathUtil.isNear(
            0,
            pose3d.getRotation().getY(),
            Units.degreesToRadians(VisionConstants.ROTATION_TOLERANCE))) {
      c.reject = "impossible-rotation";
      return c;
    }
    if (Math.abs(pose3d.getZ()) > VisionConstants.Z_TOLERANCE) {
      c.reject = "impossible-height";
      return c;
    }
    if (!isPoseOnField(c.pose, VisionConstants.FIELD_MARGIN)) {
      c.reject = "off-field";
      return c;
    }
    if (!isVelocityPlausible(c.pose, ts, st.lastPose[mode], st.lastPoseTs[mode], underDefense)) {
      c.reject = "velocity-implausible";
      return c;
    }

    // ---- tag quality
    int tagCount = obs.tagCount();
    c.spread = getMultiTagSpread(tags, pose3d, AllianceUtils.FIELD_LAYOUT);
    if (c.spread > VisionConstants.SPREAD_REJECT) {
      Logger.recordOutput(KEY_SPREAD[cam], c.spread);
      c.reject = "inter-tag-inconsistent";
      return c;
    }
    c.maxAmbiguity = getMaxAmbiguity(tags);
    double avgDist = obs.averageTagDistance();
    if (avgDist <= 0.01) avgDist = meanDistance(tags);

    if (tagCount == 1) {
      if (c.maxAmbiguity >= VisionConstants.MAX_AMBIGUITY_SINGLE) {
        c.reject = "too ambiguious";
        return c;
      }
      if (c.mt2 && avgDist > VisionConstants.MAX_DISTANCE_MT2_SINGLE) {
        c.reject = "too far";
        return c;
      }
    } else {
      double maxDist =
          c.mt2 ? VisionConstants.MAX_DISTANCE_MT2_MULTI : VisionConstants.MAX_DISTANCE_MT1_MULTI;
      if (avgDist > maxDist) {
        c.reject = "too far";
        return c;
      }
    }

    // ---- odometry residual at the frame time, BEFORE this measurement is applied
    var odomOpt = drivetrain.samplePoseAt(Utils.fpgaToCurrentTime(ts));
    c.odomAtFrame = odomOpt.orElse(null);
    boolean trustedForDefense =
        tagCount >= 2
            && c.spread < VisionConstants.SPREAD_INFLATE_START
            && omega < VisionConstants.BLUR_SOFT_OMEGA;
    if (c.odomAtFrame != null) {
      c.hasResidual = true;
      c.residual = c.odomAtFrame.getTranslation().getDistance(c.pose.getTranslation());
      c.trustedForDefense = trustedForDefense; // EMA is fed in commit(), accepted frames only
    }

    boolean headingOk = true;
    if (!c.mt2 && c.odomAtFrame != null) {
      double headingErr =
          Math.abs(
              MathUtil.angleModulus(
                  c.pose.getRotation().getRadians() - c.odomAtFrame.getRotation().getRadians()));
      Logger.recordOutput(KEY_HEADING_ERR[cam], Math.toDegrees(headingErr));
      headingOk = headingErr < VisionConstants.MT1_HEADING_REJECT;
    }

    c.visionTrusted =
        c.maxAmbiguity < VisionConstants.RESET_MAX_AMBIGUITY
            && tagCount >= VisionConstants.RESET_MIN_TAGS;
    c.highConfidence =
        c.visionTrusted
            && c.spread < VisionConstants.DEFENSE_RESET_MAX_SPREAD
            && avgDist < VisionConstants.HIGH_CONF_MAX_DIST
            && omega < VisionConstants.BLUR_SOFT_OMEGA;

    double hard =
        underDefense ? VisionConstants.INNOVATION_HARD_DEFENSE : VisionConstants.INNOVATION_HARD;
    c.largeInnovation = c.hasResidual && c.residual > hard;
    // ---- std devs
    double ambInflation =
        tagCount == 1 ? 1.0 / Math.pow(1.0 - Math.min(c.maxAmbiguity, 0.95), 2.0) : 1.0;
    double xy;
    double theta = -1; // <= 0 means "don't use vision heading"
    if (c.mt2) {
      double harmonic = computeHarmonicSum(tags);
      if (harmonic <= 0) harmonic = 1.0 / (avgDist * avgDist + 1e-6);
      xy = A_XY_MT2.get() * Math.pow(avgDist, P_XY.get()) / Math.sqrt(harmonic) * ambInflation;
    } else {
      double baseline =
          Math.max(obs.tagSpan() / Math.max(avgDist, 0.1), VisionConstants.MIN_ANGULAR_BASELINE);
      double condition = 1.0 / baseline; // avgDist / tagSpan (dimensionless)
      xy = A_XY_MT1.get() * condition * ambInflation * MT1_ROTATION_PENALTY.get();
      if (headingOk) {
        theta =
            VisionConstants.STD_DEVS_MT1_THETA
                * Math.max(1.0, condition / VisionConstants.THETA_CONDITION_REF);
      }
    }

    // Viewing angle: oblique tags are noisier than distance alone suggests.
    double view = viewInflation(tags);
    xy *= view;
    if (theta > 0) theta *= view;

    // Inter-tag spread
    if (c.spread > VisionConstants.SPREAD_INFLATE_START) {
      double f = Math.pow(c.spread / VisionConstants.SPREAD_INFLATE_START, 2.0);
      xy *= f;
      if (theta > 0) theta *= f;
    }

    // Under defense, trust high-quality vision more. Never for single-tag or blurred frames.
    if (underDefense && trustedForDefense) {
      xy *= DEFENSE_STD_DEV_SCALE.get();
    }

    // Motion: latency jitter turns speed and rotation into position error.
    double jitter = LATENCY_JITTER_SEC.get();
    xy = Math.hypot(xy, (speed + omega * CAMERA_RADIUS[cam]) * jitter);
    if (theta > 0) theta = Math.hypot(theta, omega * jitter);

    // Stationary and enabled: odometry isn't drifting, don't let vision jitter the pose.
    if (DriverStation.isEnabled()
        && speed < VisionConstants.STATIONARY_SPEED
        && omega < VisionConstants.STATIONARY_SPEED) {
      xy *= VisionConstants.STATIONARY_INFLATION;
    }

    // Soft innovation penalty. Skipped under defense: odometry is the suspect there.
    if (!underDefense
        && c.hasResidual
        && c.residual > VisionConstants.INNOVATION_SOFT
        && !c.largeInnovation) {
      xy *= c.residual / VisionConstants.INNOVATION_SOFT;
    }

    // Cross-camera agreement: if another camera accepted a frame at nearly the same time and
    // disagrees by more than motion can explain, distrust this one.
    for (int j = 0; j < NUM_CAMS; j++) {
      if (j == cam) continue;
      CameraState o = cameraStates[j];
      if (o.lastAcceptedPose == null) continue;
      double dt = Math.abs(ts - o.lastAcceptedAnyTs);
      if (dt > VisionConstants.CROSS_CAM_WINDOW) continue;
      double d = o.lastAcceptedPose.getTranslation().getDistance(c.pose.getTranslation());
      if (d > VisionConstants.CROSS_CAM_BASE + speed * dt) {
        xy *= VisionConstants.CROSS_CAM_INFLATION;
        Logger.recordOutput(KEY_CROSS_CAM[cam], d);
        break;
      }
    }

    c.xyStd = xy;
    c.thetaStd = theta > 0 ? theta : Double.MAX_VALUE;
    if (!Double.isFinite(c.xyStd)) {
      c.reject = "bad-std";
    }
    return c;
  }

  // ------------------------------------------------------------------ commit

  private void commit(int cam, Candidate c, boolean underDefense) {
    if (c.reject != null) {
      publish(cam, c);
      return;
    }
    int mode = c.mt2 ? MT2 : MT1;
    double ts = c.obs.timestamp();

    // ---- reset decision
    String resetReason = null;
    if (!isPoseOnField(odomNow, VisionConstants.ODOM_FIELD_MARGIN) && c.visionTrusted) {
      resetReason = "odometry-reset";
    } else if (residualLatched
        && c.highConfidence
        && c.hasResidual
        && c.residual > VisionConstants.DEFENSE_RESET_DISAGREEMENT) {
      resetReason = "odometry-reset-defense";
    } else if (c.largeInnovation) {
      // A frame that disagrees hugely with odometry is either a teleported robot or a bad solve
      // (mirrored/symmetric tags). Only believe it if a second, independent frame agrees.
      if (!c.highConfidence) {
        c.reject = "innovation-low-confidence";
        publish(cam, c);
        return;
      }
      if (corroborate(cam, c)) {
        resetReason = "odometry-reset-corroborated";
      } else {
        c.reject = "innovation-uncorroborated";
        publish(cam, c);
        return;
      }
    }

    if (resetReason != null) {
      if (tryReset(c, resetReason)) {
        c.note = resetReason;
        markAccepted(cam, mode, c);
        publish(cam, c);
        return; // do NOT also apply it as a measurement
      }
      if (c.largeInnovation) {
        c.reject = "reset-cooldown";
        publish(cam, c);
        return;
      }
      // cooldown active on a non-large frame: fall through to a normal measurement
    }

    // ---- normal measurement
    // Feed the defense signal only from frames we actually accept. Rejected outliers (and the
    // MT1 half of a fused pair, which is rejected as fused-into-mt2) must not be able to turn
    // defense mode on, because defense mode loosens the very gates that rejected them.
    if (c.trustedForDefense && c.hasResidual) {
      updateResidualEma(Math.min(c.residual, VisionConstants.INNOVATION_HARD));
    }
    Matrix<N3, N1> stdDevs = VecBuilder.fill(c.xyStd, c.xyStd, c.thetaStd);
    drivetrain.addVisionMeasurement(c.pose, Utils.fpgaToCurrentTime(ts), stdDevs);

    if (m_showVisionOnField != null) {
      m_showVisionOnField.showPointInTimeVisionEstimate(
          ShowVisionOnField.FieldType.SIMULATION_FIELD,
          CAMERA_NAMES[cam],
          c.mt2,
          java.util.Optional.of(c.pose));
    }

    markAccepted(cam, mode, c);
    Logger.recordOutput(KEY_XY_STD[cam], c.xyStd);
    Logger.recordOutput(KEY_SPREAD[cam], c.spread);
    publish(cam, c);
  }

  private void markAccepted(int cam, int mode, Candidate c) {
    CameraState st = cameraStates[cam];
    double ts = c.obs.timestamp();
    st.lastPose[mode] = c.pose;
    st.lastPoseTs[mode] = ts;
    st.lastAcceptedTs[mode] = ts;
    st.lastAcceptedPose = c.pose;
    st.lastAcceptedAnyTs = ts;
    if (ts >= lastTimestampSeconds) {
      Logger.recordOutput("vision/fieldPose3d", c.obs.pose());
      lastFieldPose = c.pose;
      rawVisionFieldObject.setPose(lastFieldPose);
      lastTimestampSeconds = ts;
    }
  }

  /**
   * Decides whether a large-innovation, high-confidence frame may be believed, and records it as
   * pending evidence if not yet.
   *
   * <p>Agreement is judged on the implied odometry error (vision minus odometry AT each frame's own
   * timestamp), not on raw vision poses. Two frames of the same real error agree even while the
   * robot is moving; raw poses taken tens of ms apart do not.
   *
   * <p>Two ways to be believed:
   *
   * <ol>
   *   <li>A different camera agrees (independent evidence).
   *   <li>The same camera keeps agreeing for several frames over a minimum time span, but only when
   *       no other camera has contributed recently ("single source"). If another camera is actively
   *       seeing tags and has not confirmed, a lone camera is not trusted, since that camera is
   *       contradicted by the other one.
   * </ol>
   */
  private boolean corroborate(int cam, Candidate c) {
    double ts = c.obs.timestamp();
    Translation2d offset = c.pose.getTranslation().minus(c.odomAtFrame.getTranslation());

    boolean agrees =
        pendingValid
            && Math.abs(ts - pendingTs) < VisionConstants.CORROBORATION_MAX_AGE
            && pendingOffset.getDistance(offset) < VisionConstants.CORROBORATION_AGREE;

    if (!agrees) {
      startPending(cam, ts, offset);
      return false;
    }

    if (cam != pendingCam) {
      pendingValid = false; // independent camera confirmed
      return true;
    }

    // Same camera as the pending evidence. Ignore same-image duplicates (MT1/MT2 of one frame).
    if (ts - pendingTs <= VisionConstants.PAIR_TOLERANCE) return false;
    pendingCount++;
    pendingTs = ts;
    pendingOffset = offset;

    boolean singleSource = true;
    double now = now();
    for (int j = 0; j < NUM_CAMS; j++) {
      if (j == cam) continue;
      CameraState o = cameraStates[j];
      if (o.lastAcceptedPose != null
          && now - o.lastAcceptedAnyTs < VisionConstants.SINGLE_SOURCE_WINDOW) {
        singleSource = false;
        break;
      }
    }

    boolean ok =
        singleSource
            && pendingCount >= VisionConstants.SINGLE_CAM_MIN_FRAMES
            && ts - pendingFirstTs >= VisionConstants.SINGLE_CAM_MIN_SPAN;
    if (ok) pendingValid = false;
    Logger.recordOutput("vision/singleCamStreak", pendingCount);
    return ok;
  }

  private void startPending(int cam, double ts, Translation2d offset) {
    pendingValid = true;
    pendingOffset = offset;
    pendingTs = ts;
    pendingFirstTs = ts;
    pendingCam = cam;
    pendingCount = 1;
  }

  /**
   * Latency-compensated translation reset. The vision pose describes where the robot WAS at the
   * frame time, so carry it forward by the odometry motion since then. Heading is preserved.
   */
  private boolean tryReset(Candidate c, String reason) {
    double now = now();
    if (now - lastResetTime < VisionConstants.RESET_COOLDOWN) return false;

    Translation2d target = c.pose.getTranslation();
    if (c.odomAtFrame != null) {
      target = target.plus(odomNow.getTranslation().minus(c.odomAtFrame.getTranslation()));
    }
    drivetrain.resetTranslation(target);

    lastResetTime = now;
    residualEma = 0;
    lastResidualTime = 0;
    residualSamples = 0;
    residualLatched = false;
    pendingValid = false;
    pendingCount = 0;
    Logger.recordOutput("vision/lastResetReason", reason);
    Logger.recordOutput("vision/lastResetResidual", c.hasResidual ? c.residual : -1.0);
    return true;
  }

  private void publish(int cam, Candidate c) {
    int mode = c.mt2 ? MT2 : MT1;
    String reason = c.reject != null ? c.reject : (c.note != null ? c.note : "none");
    Logger.recordOutput(KEY_REJECT[mode][cam], reason);
    Logger.recordOutput(KEY_NUM_TAGS[cam], c.obs.tagCount());
    Logger.recordOutput(KEY_LAST_TS[mode][cam], cameraStates[cam].lastAcceptedTs[mode]);
    if (c.hasResidual) Logger.recordOutput(KEY_RESIDUAL[cam], c.residual);
  }

  // ------------------------------------------------------------------ defense

  private void updateResidualEma(double residual) {
    double now = now();
    if (lastResidualTime == 0 || now - lastResidualTime > VisionConstants.RESIDUAL_VALID_WINDOW) {
      residualEma = residual;
      residualSamples = 1;
    } else {
      residualSamples++;
      residualEma =
          (1 - VisionConstants.RESIDUAL_EMA_ALPHA) * residualEma
              + VisionConstants.RESIDUAL_EMA_ALPHA * residual;
    }
    lastResidualTime = now;
  }

  /**
   * Two signals: (1) high rotation with low translation (being spun), and (2) a smoothed residual
   * between trusted vision and odometry sampled at the SAME timestamp. The residual has no latency
   * bias, unlike comparing a stale vision pose against current odometry.
   */
  private boolean computeUnderDefense() {
    boolean likelySpun =
        omega > VisionConstants.DEFENSE_SPIN_OMEGA
            && speed < VisionConstants.DEFENSE_SPIN_MAX_TRANSLATION;

    boolean residualBad = false;
    if (lastResidualTime != 0
        && residualSamples >= 2 // one accepted frame alone can't flip the mode
        && now() - lastResidualTime < VisionConstants.RESIDUAL_VALID_WINDOW) {
      double enter = DEFENSE_RESIDUAL_ENTER.get();
      double threshold =
          residualLatched ? enter * VisionConstants.DEFENSE_RESIDUAL_EXIT_RATIO : enter;
      residualBad = residualEma > threshold;
    }
    residualLatched = residualBad;
    return likelySpun || residualBad;
  }

  // ------------------------------------------------------------------ helpers

  /** Replay-safe clock (follows the logged timestamp during replay). Seconds. */
  private static double now() {
    return Logger.getTimestamp() / 1.0e6;
  }

  private boolean isPoseOnField(Pose2d pose, double margin) {
    return pose.getX() >= -margin
        && pose.getX() <= AllianceUtils.FIELD_LAYOUT.getFieldLength() + margin
        && pose.getY() >= -margin
        && pose.getY() <= AllianceUtils.FIELD_LAYOUT.getFieldWidth() + margin;
  }

  /** Vision-to-vision plausibility using per-camera, per-mode last accepted pose. */
  private boolean isVelocityPlausible(
      Pose2d newPose,
      double newTimestamp,
      Pose2d lastPose,
      double lastTimestamp,
      boolean underDefense) {
    if (lastPose == null) return true;
    double dt = newTimestamp - lastTimestamp;
    // After a long gap this check can't say anything; the odometry innovation gate covers it.
    if (dt <= 0 || dt > 1.0) return true;
    double dist = newPose.getTranslation().getDistance(lastPose.getTranslation());
    double limit =
        underDefense
            ? VisionConstants.MAX_VISION_IMPLIED_SPEED_DEFENSE
            : VisionConstants.MAX_VISION_IMPLIED_SPEED;
    return dist / dt < limit;
  }

  /**
   * RMS of (distance implied by the reported pose) - (distance Limelight measured) per tag. Returns
   * 0 for single-tag, SPREAD_REJECT+1 if any tag ID is unknown.
   */
  private double getMultiTagSpread(
      TagObservation[] tags, Pose3d reportedPose, AprilTagFieldLayout layout) {
    if (layout == null || tags == null || tags.length < 2) return 0.0;
    double sumSqErr = 0;
    int count = 0;
    for (TagObservation t : tags) {
      var tagPose = layout.getTagPose(t.id());
      if (tagPose.isEmpty()) return VisionConstants.SPREAD_REJECT + 1.0;
      double implied = reportedPose.getTranslation().getDistance(tagPose.get().getTranslation());
      double err = implied - t.distToRobot();
      sumSqErr += err * err;
      count++;
    }
    return count == 0 ? 0.0 : Math.sqrt(sumSqErr / count);
  }

  /**
   * Viewing-angle inflation (>= 1). Tag image area scales like cos(angle) / d^2, so area * d^2 / K
   * estimates cos(angle). Needs TAG_AREA_K calibrated from logs.
   */
  private double viewInflation(TagObservation[] tags) {
    double k = TAG_AREA_K.get();
    if (k <= 0) return 1.0;
    double sum = 0;
    int n = 0;
    for (TagObservation t : tags) {
      if (t.distToCamera() <= 0.1 || t.area() <= 0) continue;
      double ratio = t.area() * t.distToCamera() * t.distToCamera() / k;
      sum += MathUtil.clamp(ratio, 0.3, 1.0);
      n++;
    }
    return n == 0 ? 1.0 : 1.0 / (sum / n);
  }

  private double meanDistance(TagObservation[] tags) {
    double sum = 0;
    int n = 0;
    for (TagObservation t : tags) {
      double d = t.distToRobot() > 0.01 ? t.distToRobot() : t.distToCamera();
      if (d > 0.01) {
        sum += d;
        n++;
      }
    }
    return n == 0 ? 1.0 : sum / n;
  }

  private double computeHarmonicSum(TagObservation[] tags) {
    if (tags == null || tags.length == 0) return 0.0;
    double sum = 0.0;
    for (TagObservation t : tags) {
      double dist = t.distToRobot() > 0.01 ? t.distToRobot() : t.distToCamera();
      if (dist > 0.01) sum += 1.0 / (dist * dist);
    }
    return sum;
  }

  /** Maximum ambiguity across the given tags (one bad tag poisons a solve). */
  public double getMaxAmbiguity(TagObservation[] tags) {
    if (tags == null || tags.length == 0) return 0;
    double max = 0;
    for (TagObservation t : tags) max = Math.max(max, t.ambiguity());
    return max;
  }

  // ------------------------------------------------------------------ public API

  public int getNumTargets() {
    int n = 0;
    for (int i = 0; i < NUM_CAMS; i++) {
      n += Math.max(inputs[i].mt1Tags.length, inputs[i].mt2Tags.length);
    }
    return n;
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

  private void updateCameraView() {
    robotField.setRobotPose(drivetrain.inputs.Pose);
    Pose3d drive = new Pose3d(odomNow);
    Logger.recordOutput(
        "vision/compBotLeftCameraView", drive.transformBy(CAMERA_TRANSFORMS[CAM_A]));
    Logger.recordOutput(
        "vision/compBotFrontCameraView", drive.transformBy(CAMERA_TRANSFORMS[CAM_B]));
    Logger.recordOutput(
        "vision/compBotRightCameraView", drive.transformBy(CAMERA_TRANSFORMS[CAM_C]));
  }

  public void setShowVisionOnField(ShowVisionOnField m_showVisionOnField) {
    this.m_showVisionOnField = m_showVisionOnField;
  }
}
