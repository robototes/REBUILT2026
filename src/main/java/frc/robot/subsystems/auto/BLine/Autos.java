package frc.robot.subsystems.auto.BLine;

import bline.commands.BLineCommandsV2;
import bline.commands.FollowPathV2;
import bline.following.DriveType;
import bline.path.HandoffMode;
import bline.path.Path;
import bline.path.Path.PathElement;
import choreo.auto.AutoChooser;

import com.ctre.phoenix6.swerve.SwerveRequest.PointWheelsAt;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.Robot;
import frc.robot.Subsystems;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.CustomLoggedAutoChooser;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.WaitUntilCommand;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Distance;

/**
 * Manages autonomous path initialization, registration, selection, and execution.
 *
 * <p>Connects BLine paths to the autonomous chooser and constructs commands for following paths,
 * resetting robot pose, and coordinating autonomous actions.
 */
public class Autos {

  private Subsystems systems;

  /** Chooser used to select which autonomous routine the robot will execute. */
  //private final CustomLoggedAutoChooser autoChooser = new CustomLoggedAutoChooser();

  /** AdvantageKit-logged NetworkTables value representing the autonomous start delay. */
  private final TunableDouble autoDelay = Tunables.addDouble("Auto Delay", 0.0);

  /** Controls whether the selected autonomous path is mirrored across the field. */
  private final TunableBoolean autoMirror =
      Tunables.addBoolean("Mirrored Auto(Left Auto)", false);

  private FollowPathV2.Builder pathBuilder;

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

  private final List<String> names = new ArrayList<>();

  /** Maps autonomous routine names to the paths used by those routines. */
  public final Map<String, List<Path>> pathsMap = new LinkedHashMap<>();

  // ============= BLINE PATHS(SEASON SPECIFIC)=============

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
  private final Selectable<Supplier<Command>> autoChooser = new Selectable<>();
  /** Default path with a configured handoff threshold. */
  private final TunedPath tunedPath3 = TunedPath.of("default", 0.15);

  private final TunedPath tunedPath4 = TunedPath.of("SOTM TEST", 0.15);
  private final TunedPath tunedPath5 = TunedPath.of("FIRST SLOW", 0.15);
  private final TunedPath tunedPath6 = TunedPath.of("secondneutraltrench SLOW", 0.15);

  /** Field visualization used to display autonomous path information. */
  private final Field2d field = new Field2d();

  // ============= CONFIGURATION =============

  /**
   * Initializes the autonomous system using the provided robot subsystems.
   *
   * <p>Initializes paths and registers event triggers that allow BLine paths to activate
   * subsystems. NOTE: Register season specific commands
   *
   * @param s the robot subsystems
   */
  public void init(Subsystems s) {
    systems = s;
    initializePaths();

    FollowPathV2.registerEventTrigger("intake", AutosCommands.intakeCommand());
    FollowPathV2.registerEventTrigger("SOTMOn", () -> {});
    FollowPathV2.registerEventTrigger("SOTMOff", () -> {});
}

  /** Configures the shared swerve follower before registering any autonomous routines. */
  public void configure(Subsystems s) {
    /* The V2 builder needs the reset callback even for paths that continue from a previous leg.
     * Only commands that call withPoseReset() will invoke it. */
    pathBuilder =
        new FollowPathV2.Builder(
                DriveType.SWERVE,
                s.drivebaseSubsystem,
                () -> s.drivebaseSubsystem.getState().Pose,
                s.drivebaseSubsystem::resetPose,
                () -> s.drivebaseSubsystem.getState().Velocity,
                (speeds) ->
                    s.drivebaseSubsystem.setControl(
                        new SwerveRequest.ApplyRobotVelocity()
                            .withVelocity(speeds.discretize(0.020))),
                new PIDController(3.0, 0.0, 0.0),
                new PIDController(5.0, 0.0, 0.0),
                new PIDController(2.0, 0.0, 0.0))
            .withDefaultShouldFlip();
    registerAutos();
    System.out.println("[Autos] Selected: " + autoChooser.getSelectedName());
System.out.println("[Autos] Has selected supplier: " + (autoChooser.getSelected() != null));
autoChooser.onChange((name, selected) -> autoChooser.updateTunable());
    Tunables.publish("Auto Chooser", autoChooser);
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
    if (pathsInitialized) return;
    path12.setMirrored(!isMirrored());

    pathsMap.put("Default Auto", List.of(Path3));
    pathsMap.put("SOTM TEST", List.of(path4));
    pathsMap.put("PASSING TEST", List.of(path4));
    pathsMap.put("TRIPLE NEUTRAL ZONE(NOT THREE CYCLES)", List.of(path8, path7, path9));
    pathsMap.put("TRIPLE TRENCH", List.of(path8, path7, path10));
    pathsMap.put("OTHER TRIPLE TRENCH", List.of(path12, path11, path10));
    pathsMap.put("Single Sweep SOTM TEST", List.of(path12, path4));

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

  public List<String> getNames() {
    return names;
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
    String selectedAuto = autoChooser.getSelectedName();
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
    autoChooser.addDefault(
        "Default Auto",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                followUntil(tunedPath3, true),
                AutosCommands.launcherCommand(systems)));


    autoChooser.add(
        "SOTM TEST",
        () ->
         Commands.sequence(Commands.waitSeconds(getDelay()), getFollowPath(path4, true)));
    autoChooser.add(
        "Single Sweep SOTM TEST",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path12, true),
                AutosCommands.launcherCommand(4, systems),
                getFollowPath(path4, false)));

    autoChooser.add(
        "TRIPLE NEUTRAL ZONE(NOT THREE CYCLES)",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path8, true),
                AutosCommands.launcherCommand(4, systems),
                getFollowPath(path7, false),
                AutosCommands.launcherCommand(3.5, systems),
                getFollowPath(path9, false),
                AutosCommands.launcherCommand(systems)));
    autoChooser.add(
        "TRIPLE TRENCH",
        () ->
        
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path8, true),
                AutosCommands.launcherCommand(4, systems),
                getFollowPath(path7, false),
                AutosCommands.launcherCommand(3.5, systems),
                getFollowPath(path10, false),
                AutosCommands.launcherCommand(systems)));
    autoChooser.add(
        "OTHER TRIPLE TRENCH",
        () ->
            Commands.sequence(
                Commands.waitSeconds(getDelay()),
                getFollowPath(path12, true),
                AutosCommands.launcherCommand(4, systems),
                getFollowPath(path11, false),
                AutosCommands.launcherCommand(3.5, systems),
                getFollowPath(path10, false),
                AutosCommands.launcherCommand(systems)));

    autosRegistered = true;
  }

  // ============= AUTO SELECTION ============

  /**
   * Returns the command associated with the currently selected autonomous routine.
   *
   * @return the selected autonomous command
   */
  public Command selectedCommand() {
    Supplier<Command> selected = autoChooser.getSelected();

    if (selected == null) {
        System.out.println("[Autos] No selection available; using Default Auto.");
        return Commands.sequence(
            Commands.waitSeconds(getDelay()),
            followUntil(tunedPath3, true),
            AutosCommands.launcherCommand(systems));
    }

    return selected.get();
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
    boolean flip = flipForAlliance && AllianceFlipUtil.isRedAlliance();
    return transformedPath(getSelectedPath(), flip, isMirrored()).getStartPose();
  }

  /* SUPERTEST can start mirrored. The V2 API sets an absolute reflection instead of toggling it.
   * Combine the source and dashboard states so preview and execution agree. */
  private static boolean shouldMirror(Path path, boolean mirror) {
    return path.isMirrored() != mirror;
  }

  static Path transformedPath(Path path, boolean flip, boolean mirror) {
    return path.copy().setFlipped(flip).setMirrored(shouldMirror(path, mirror));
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
    String selectedAuto = autoChooser.getSelectedName();
    return pathsMap.getOrDefault(selectedAuto, List.of(Path3));
  }

  // ============= AUTO BUILDER HELPERS =============

  private FollowPathV2 getFollowPath(Path path, boolean resetPose) {
    return buildFollower(pathBuilder, path, resetPose, this::isMirrored);
  }

  static FollowPathV2 buildFollower(
      FollowPathV2.Builder builder, Path path, boolean resetPose, BooleanSupplier mirror) {
    Path execution = radiusHandoffs(path);
    FollowPathV2 command =
        builder.build(execution).withShouldMirror(() -> shouldMirror(execution, mirror.getAsBoolean()));
    return resetPose ? command.withPoseReset() : command;
  }

  /* The 2026 follower used radius-only handoffs even when a file specified progress.
   * V2 target settings override path defaults, so adjust only the execution copy. */
  static Path radiusHandoffs(Path source) {
    Path path = source.copy().setHandoffMode(HandoffMode.RADIUS);
    int count = path.getPathElements().size();
    for (int i = 0; i < count; i++) {
      switch (path.getElement(i)) {
        case Path.Waypoint waypoint ->
            path.setElement(i, waypoint.withHandoffMode(HandoffMode.RADIUS));
        case Path.TranslationTarget target ->
            path.setElement(i, target.withHandoffMode(HandoffMode.RADIUS));
        default -> {}
      }
    }
    return path;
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
    return autoDelay.getAsDouble();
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
    FollowPathV2 pathCommand = getFollowPath(path, resetPose);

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
    FollowPathV2 pathCommand = getFollowPath(TunedPath.getPath(path), resetPose);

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

    Path path = transformedPath(selectedPath, AllianceFlipUtil.isRedAlliance(), isMirrored());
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
   * behavior to run as intended.(BEST FOR WHEN YOU SPECIFICALLY NEED TO END SOTM AT THE END OF A
   * PATH)
   *
   * @param path the path to follow
   * @param command the command to run parallel with the path
   * @param resetPose says whether to reset pose from current pose
   * @param state the atomic boolean value to change between true/false
   * @return the combined path-following and shoot-on-the-move command
   */
  public Command runWithPath(Path path, Command command, boolean resetPose, AtomicBoolean state) {
    return BLineCommandsV2.sequence(
            Commands.runOnce(() -> state.set(false)),
            BLineCommandsV2.parallel(
                getFollowPath(
                    path, resetPose), // true if first path of auto, otherwise false as arguement
                command))
        .finallyDo(interrupted -> state.set(false));
  }
}
