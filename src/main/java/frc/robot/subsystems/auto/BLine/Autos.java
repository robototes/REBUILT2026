package frc.robot.subsystems.auto.BLine;

import static edu.wpi.first.units.Units.Meters;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.PointWheelsAt;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Robot;
import frc.robot.Subsystems;
import frc.robot.lib.BLine.BLineCommands;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.lib.BLine.Path.PathElement;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.LoggedAutoChooser;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Manages autonomous path initialization, registration, selection, and execution.
 *
 * <p>Connects BLine paths to the autonomous chooser and constructs commands for following paths,
 * resetting robot pose, and coordinating autonomous actions.
 */
public class Autos {

  private Subsystems systems;

  /** Chooser used to select which autonomous routine the robot will execute. */
  private final LoggedAutoChooser autoChooser = new LoggedAutoChooser("Auto Chooser");

  /** AdvantageKit-logged NetworkTables value representing the autonomous start delay. */
  private final LoggedNetworkNumber autoDelay = new LoggedNetworkNumber("Auto Delay", 0.0);

  /** Controls whether the selected autonomous path is mirrored across the field. */
  private final LoggedNetworkBoolean autoMirror =
      new LoggedNetworkBoolean("Mirrored Auto(Left Auto)", false);

  /** Builder that creates path-following commands with a pose reset. */
  private FollowPath.Builder pathBuilder;

  /** Builder that creates path-following commands without resetting the robot pose. */
  private FollowPath.Builder noResetPathBuilder;

  /** Swerve request used to point the robot's modules in a specified direction. */
  private SwerveRequest.PointWheelsAt pointWheelsAt = new PointWheelsAt();

  /** NetworkTables entry used to retrieve the autonomous delay value. */
  private final NetworkTableEntry autoDelayEntry =
      NetworkTableInstance.getDefault().getTable("Autos").getEntry("Auto Delay");

  /** Prevents the BLine paths from being initialized more than once. */
  private boolean pathsInitialized = false;

  /** Prevents autonomous routines from being registered more than once. */
  private boolean autosRegistered = false;

  /** Collection containing the initialized BLine paths. */
  private final List<Path> paths = new ArrayList<>();

  /** Maps autonomous routine names to the paths used by those routines. */
  public final Map<String, List<Path>> pathsMap = new LinkedHashMap<>();

  // ============= BLINE PATHS(SEASON SPECIFIC)=============

  /** First neutral trench path. */
  private final Path Path1 = new Path("FirstNeutralTrench");

  /** Second neutral trench path. */
  private final Path Path2 = new Path("SecondNeutralTrench");

  /** Default autonomous path. */
  private final Path Path3 = new Path("default");

  private final Path path4 = new Path("SOTM TEST");
  private final Path path5 = new Path("FIRST SLOW");
  private final Path path6 = new Path("secondneutraltrench SLOW");
  private final Path path7 = new Path("secondneutraltrench TURBO");
  private final Path path8 = new Path("FIRST TURBO");
  private final Path path9 = new Path("THIRD CYCLE");
  private final Path path10 = new Path("FULL THIRD CYCLE");
  private final Path path11 = new Path("second swipe");
  private final Path path12 = new Path("SUPERTEST");

  /** First neutral trench path with a configured handoff threshold. */
  private final TunedPath tunedPath1 = TunedPath.of("FirstNeutralTrench", 0.15);

  /** Second neutral trench path with a configured handoff threshold. */
  private final TunedPath tunedPath2 = TunedPath.of("SecondNeutralTrench", 0.15);

  /** Default path with a configured handoff threshold. */
  private final TunedPath tunedPath3 = TunedPath.of("default", 0.15);

  private final TunedPath tunedPath4 = TunedPath.of("SOTM TEST", 0.15);
  private final TunedPath tunedPath5 = TunedPath.of("FIRST SLOW", 0.15);
  private final TunedPath tunedPath6 = TunedPath.of("secondneutraltrench SLOW", 0.15);

  /** Field visualization used to display autonomous path information. */
  private final Field2d field = new Field2d();

  // ============= CONFIGURATION =============

  /**
   * Creates and configures a BLine path builder for the robot's drivetrain.
   *
   * <p>Configures the drivetrain state suppliers, output method, PID controllers, alliance
   * flipping, mirroring, and translation handoff behavior.
   *
   * <p>Also calls {@link #registerAutos()} to register the available autonomous routines.
   *
   * @param s the robot subsystems used by the path builder
   * @param builder the builder being configured
   * @return the configured path builder
   */
  private FollowPath.Builder createPathBuilder(Subsystems s, FollowPath.Builder builder) {

    builder =
        new FollowPath.Builder(
                s.drivebaseSubsystem,
                () -> s.drivebaseSubsystem.getState().Pose,
                () -> s.drivebaseSubsystem.getState().Speeds,
                (speeds) ->
                    s.drivebaseSubsystem.setControl(
                        new SwerveRequest.ApplyRobotSpeeds()
                            .withSpeeds(ChassisSpeeds.discretize(speeds, 0.020))),
                new PIDController(3.0, 0.0, 0.0),
                new PIDController(5.0, 0.0, 0.0),
                new PIDController(2.0, 0.0, 0.0))
            .withDefaultShouldFlip()
            .withShouldMirror(() -> autoMirror.get())
            .withTRatioBasedTranslationHandoffs(
                false); // T Ratio checks if PROJECTED progress will reach target OR if it is within
    // the tolerance as a finish condition
    registerAutos();
    return builder;
  }

  /**
   * Initializes the autonomous system using the provided robot subsystems.
   *
   * <p>Initializes paths and registers event triggers that allow BLine paths to activate
   * subsystems. NOTE: Register season specific commands
   *
   * @param s the robot subsystems
   */
  public void init(Subsystems s) {
    // TODO add AdvantageScope logging at some point
    systems = s;

    initializePaths();
    FollowPath.registerEventTrigger("intake", AutosCommands.intakeCommand());
    FollowPath.registerEventTrigger("shoot", AutosCommands.launcherCommand(5, s));
    FollowPath.registerEventTrigger("SOTMOn", () -> AutosCommands.shouldSOTM.set(true));
    FollowPath.registerEventTrigger("SOTMOff", () -> AutosCommands.shouldSOTM.set(false));
  }

  /**
   * Configures the path builders used to generate autonomous path commands.
   *
   * <p>The regular builder resets the robot's pose when starting a path. The no-reset builder
   * leaves the current robot pose unchanged.
   *
   * @param s the robot subsystems
   */
  public void configure(Subsystems s) {

    pathBuilder =
        createPathBuilder(s, pathBuilder)
            .withPoseReset(pose -> s.drivebaseSubsystem.resetPose(pose));
    noResetPathBuilder = createPathBuilder(s, noResetPathBuilder).withPoseReset(pose -> {});
  }

  /**
   * Initializes paths for unit testing.
   *
   * <p>Uses the same path initialization process as the normal autonomous system.
   */
  public void unitTestInit() {
    initializePaths();
  }

  // ============= PATH INITIALIZATION =============

  /**
   * Initializes the available BLine paths and associates them with autonomous routines. NOTE: These
   * should use season specific paths
   *
   * <p>Each autonomous name is mapped to its corresponding list of paths. This method only performs
   * initialization once.
   */

  public void initializePaths() {
    if(!autoMirror.get()) {
   path12.mirror();
    }

    if (pathsInitialized) return;

    pathsMap.put("SingleNeutralTrench", List.of(Path1));
    pathsMap.put("DoubleNeutralTrench", List.of(Path1, Path2));
    pathsMap.put("Default Auto", List.of(Path3));
    pathsMap.put("SOTM TEST", List.of(path4));
    pathsMap.put("FIRST SLOW", List.of(path5));
    pathsMap.put("DoubleNeutralTrench SLOW", List.of(path5, path6));

    pathsMap.values().forEach(pathList -> pathList.forEach(p -> paths.add(p)));

    pathsInitialized = true;
  }

  /**
   * Returns the collection of initialized BLine paths.
   *
   * @return the list of available paths
   */
  public List<Path> getPaths() {
    return paths;
  }

  /**
   * Retrieves a path from the initialized path list using its index.
   *
   * @param index the index of the requested path
   * @return the path at the specified index
   */
  public Path getPath(int index) {
    return paths.get(index);
  }

  /**
   * Returns the mapping between autonomous routine names and their paths.
   *
   * @return the map of autonomous names to path lists
   */
  public Map<String, List<Path>> getMap() {
    return pathsMap;
  }

  /**
   * Combines all initialized path elements into one Path object.
   *
   * <p>Useful when a single path representation is needed for visualization.
   *
   * @return a combined path containing the elements from every initialized path
   */
  public Path getPathsToDraw() {
    Path ultraPath = new Path();
    for (Path path : getPaths()) {
      for (PathElement element : path.getPathElements()) {
        ultraPath.addPathElement(element);
      }
    }
    return ultraPath;
  }

  /**
   * Returns the first path associated with the currently selected autonomous routine.
   *
   * @return the first path belonging to the selected autonomous routine
   * @throws IllegalStateException if the selected routine has no registered paths
   */
  public Path getSelectedPath() {
    String selectedAuto = autoChooser.getSelected();
    List<Path> selectedPaths = pathsMap.getOrDefault(selectedAuto, List.of(Path3));

    if (selectedPaths == null || selectedPaths.isEmpty()) {
      // return Path3;
      throw new IllegalStateException(
          "No BLine path for selected auto '"
              + selectedAuto
              + "'. Expected one of: "
              + pathsMap.keySet());
    }

    return selectedPaths.get(0);
  }

  /**
   * Returns the names of all autonomous paths registered in the path map.
   *
   * @return a list of autonomous routine names
   */
  public List<String> getBLinePathsNames() {
    return new ArrayList<>(pathsMap.keySet());
  }

  /**
   * Returns the autonomous chooser used to select the active routine.
   *
   * @return the logged autonomous chooser
   */
  public LoggedAutoChooser getAutoChooser() {
    return autoChooser;
  }

  // ============= AUTO REGISTRATION =============

  /**
   * Registers the autonomous commands available in the chooser.
   *
   * <p>Each routine is built as a command sequence that can orient the modules, wait for the
   * configured delay, follow its paths, and operate the launcher. NOTE: These should use season
   * specific paths
   *
   * <p>Registration is performed only once.
   */
  private void registerAutos() {

    if (autosRegistered) return;
    autoChooser.addCmd(
        "default",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                followUntil(tunedPath3, true),
                AutosCommands.launcherCommand(systems)));

    autoChooser.addCmd(
        "SingleNeutralTrench",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                followUntil(
                    TunedPath.getPath(tunedPath1),
                    Meters.of(TunedPath.getHandOffThreshold(tunedPath1)),
                    true),
                AutosCommands.launcherCommand(systems)));

    autoChooser.addCmd(
        "DoubleNeutralTrench",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                followUntil(
                    TunedPath.getPath(tunedPath1),
                    Meters.of(TunedPath.getHandOffThreshold(tunedPath1)),
                    true),
                AutosCommands.launcherCommand(5, systems),
                followUntil(
                    TunedPath.getPath(tunedPath2),
                    Meters.of(TunedPath.getHandOffThreshold(tunedPath2)),
                    true),
                AutosCommands.launcherCommand(systems)));
    /*   autoChooser.addCmd(
    "SOTM TEST TUNEDPATH",
    () ->
        Commands.sequence(
                 orientModules(path4),
            Commands.waitSeconds(getDelay()),
            followUntil(
                TunedPath.getPath(tunedPath4),
                Meters.of(TunedPath.getHandOffThreshold(tunedPath4)),
                true))); */
    /*
                 autoChooser.addCmd(
    "DoubleNeutralTrench SLOW TUNEDPATH",
    () ->
        Commands.sequence(
           orientModules(path5),
            Commands.waitSeconds(getDelay()),
            followUntil(
                TunedPath.getPath(tunedPath5),
                Meters.of(TunedPath.getHandOffThreshold(tunedPath5)),
                true),AutosCommands.launcherCommand(5, systems),
                orientModules(path6),
                followUntil(
                TunedPath.getPath(tunedPath6),
                Meters.of(TunedPath.getHandOffThreshold(tunedPath6)),
                false))); */

    autoChooser.addCmd(
        "SOTM TEST",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                runWithPath(path4, AutosCommands.SOTM(systems), true, AutosCommands.shouldSOTM)));

    autoChooser.addCmd(
        "TRIPLE NEUTRAL ZONE(NOT THREE CYCLES)",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path8, true),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path7, false),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path9, false),
                AutosCommands.launcherCommand(systems)));
    autoChooser.addCmd(
        "TRIPLE TRENCH",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path8, true),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path7, false),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path10, false),
                AutosCommands.launcherCommand(systems)));
                 autoChooser.addCmd(
        "OTHER TRIPLE TRENCH",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path12, true),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path11, false),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path10, false),
                AutosCommands.launcherCommand(systems)));


    autoChooser.addCmd(
        "DoubleNeutralTrench SLOW ",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path5, true),
                AutosCommands.launcherCommand(5, systems),
                getFollowPath(path6, false),
                AutosCommands.launcherCommand(5, systems)));

    autosRegistered = true;
  }

  // ============= AUTO SELECTION ============

  /**
   * Returns the command associated with the currently selected autonomous routine.
   *
   * @return the selected autonomous command
   */
  public Command selectedCommand() {
    return autoChooser.selectedCommand();
  }

  /**
   * Returns the selected autonomous starting pose in blue-field coordinates, with the configured
   * mirror setting applied.
   *
   * <p>GroundTruthSim applies the alliance flip when cycling reset positions.
   *
   * @return the selected starting pose
   */
  public Pose2d getSelectedAutoStartingPose() {
    return getSelectedAutoStartingPose(false);
  }

  /**
   * Returns the selected autonomous starting pose with the alliance transformation applied.
   *
   * <p>Matches BLine's flip-then-mirror order for the actual autonomous start. Use this pose before
   * the path command performs its own pose reset.
   *
   * @return the starting pose after alliance flipping and optional mirroring
   */
  public Pose2d getSelectedAutoStartingPoseForAlliance() {
    return getSelectedAutoStartingPose(true);
  }

  /**
   * Calculates the selected autonomous starting pose after applying the requested transforms.
   *
   * <p>Creates a copy of the selected path so the original path is not modified. Alliance flipping
   * is applied first when requested, followed by mirroring when the mirrored-auto setting is
   * enabled.
   *
   * @param flipForAlliance whether to apply the alliance flip
   * @return the transformed starting pose
   */
  private Pose2d getSelectedAutoStartingPose(boolean flipForAlliance) {
    Path startPath = getSelectedPath().copy();
    if (flipForAlliance && DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red) {
      startPath.flip();
    }
    if (isMirrored()) {
      startPath.mirror();
    }
    return startPath.getStartPose();
  }

  /**
   * Returns this Autos instance.
   *
   * @return this object
   */
  public Autos get() {
    return this;
  }

  /**
   * Returns all paths associated with the currently selected autonomous routine.
   *
   * <p>If the selected routine does not have a mapping, the default path is returned.
   *
   * @return the selected routine's paths, or the default path
   */
  public List<Path> getSelectedPaths() {
    String selectedAuto = autoChooser.getSelected();
    return pathsMap.getOrDefault(selectedAuto, List.of(Path3));
  }

  // ============= AUTO BUILDER HELPERS =============s

  /**
   * Builds a FollowPath command using the appropriate configured builder.
   *
   * @param path the path to follow
   * @param resetPose whether the robot's pose should be reset when following the path
   * @return the constructed path-following command
   */
  private FollowPath getFollowPath(Path path, boolean resetPose) {

    return (resetPose ? pathBuilder : noResetPathBuilder).build(path);
  }

  /**
   * Builds a command for following a path.
   *
   * <p>If the autonomous subsystems or either path builder has not been configured, an empty
   * command is returned.
   *
   * @param path the path to follow
   * @param resetPose whether the robot's pose should be reset when following the path
   * @return the path-following command, or an empty command if configuration is incomplete
   */
  private Command buildPath(Path path, boolean resetPose) {
    if (systems == null || pathBuilder == null || noResetPathBuilder == null) {
      return Commands.none();
    }

    return (resetPose ? pathBuilder : noResetPathBuilder).build(path);
  }

  /**
   * Checks whether the mirrored-autonomous setting is enabled.
   *
   * @return true if autonomous paths should be mirrored
   */
  public boolean isMirrored() {
    return autoMirror.getAsBoolean();
  }

  /**
   * Retrieves the configured autonomous start delay.
   *
   * @return the delay in seconds
   */
  public double getDelay() {
    double delay = autoDelayEntry.getDouble(0.0);
    return delay;
  }

  /**
   * Creates a path-following command that ends when the remaining path distance becomes less than
   * the specified threshold.
   *
   * <p>The path command races against a wait-until command, so whichever finishes first ends the
   * combined command.
   *
   * @param path the path to follow
   * @param threshold the remaining-distance threshold that ends the command
   * @param resetPose whether to reset the robot's pose when building the path command
   * @return the combined path-following and threshold command
   */
  protected Command followUntil(Path path, Distance threshold, boolean resetPose) {
    FollowPath pathCommand = getFollowPath(path, resetPose);

    return pathCommand.raceWith(
        new WaitUntilCommand(
            () -> pathCommand.getRemainingPathDistanceMeters() < threshold.in(Units.Meters)));
  }

  /**
   * Creates a path-following command from a TunedPath that ends when the remaining path distance
   * becomes less than the specified threshold.
   *
   * @param path the tuned path to follow
   * @param threshold the remaining-distance threshold that ends the command
   * @param resetPose whether to reset the robot's pose when building the path command
   * @return the combined path-following and threshold command
   */
  protected Command followUntil(TunedPath path, boolean resetPose) {
    FollowPath pathCommand = getFollowPath(TunedPath.getPath(path), resetPose);

    return pathCommand.raceWith(
        new WaitUntilCommand(
            () ->
                pathCommand.getRemainingPathDistanceMeters()
                    < TunedPath.getHandOffThreshold(path)));
  }

  /**
   * Creates a command that resets the drivetrain's estimated pose.
   *
   * @param pose the pose to which the robot should be reset
   * @return a command that resets the pose when scheduled
   */
  protected Command resetPoseAtStart(Pose2d pose) {
    return new InstantCommand(() -> systems.drivebaseSubsystem.resetPose(pose));
  }

  // Drivetrain method names below are team-specific placeholders.

  /**
   * Creates a command that points the drivetrain modules toward the initial module direction of the
   * selected path.
   *
   * <p>Applies alliance flipping and optional mirroring to a copy of the path before determining
   * the direction.
   *
   * @param selectedPath the path whose initial module direction should be used
   * @return a command that points the modules, or an empty command if the current heading already
   *     matches the requested direction
   */
  public Command orientModules(Path selectedPath) {
    if (Robot.isSimulation()) {
      return Commands.none();
    }

    Path path = selectedPath.copy();
    if (AllianceFlipUtil.isRedAlliance()) {
      path.flip();
    }
    if (autoMirror.get()) {
      path.mirror();
    }
    // TODO Raw heading may not be the right thing to use as a module direction for comparision also
    // this might not actually work or be needed IDK
    if (systems.drivebaseSubsystem.getState().RawHeading != path.getInitialModuleDirection()) {
      return Commands.runOnce(
          () ->
              new SwerveRequest.PointWheelsAt()
                  .withModuleDirection(path.getInitialModuleDirection()),
          systems.drivebaseSubsystem);
    }

    return Commands.none();
  }

  /**
   * Runs a path-following command alongside the shoot-on-the-move command.
   *
   * <p>Resets the SOTM flag before starting, runs the path as the deadline, and runs the launcher
   * command in parallel through the deadline group. The flag is reset again when the combined
   * command ends or is interrupted.
   *
   * <p>The path's event markers must activate the "SOTMOn" and "SOTMOff" triggers for the launcher
   * behavior to run as intended.
   *
   * @param path the path to follow
   * @param command the command to run parallel with the path
   * @param resetPose says whether to reset pose from current pose
   * @param state the atomic boolean value to change between true/false
   * @return the combined path-following and shoot-on-the-move command
   */
  public Command runWithPath(Path path, Command command, boolean resetPose, AtomicBoolean state) {
    return BLineCommands.sequence(
            Commands.runOnce(() -> state.set(false)),
            BLineCommands.parallel(
                getFollowPath(
                    path, resetPose), // true if first path of auto, otherwise false as arguement
                command))
        .finallyDo(interrupted -> state.set(false));
  }
}
