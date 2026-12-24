package frc.robot.util;

import choreo.auto.AutoChooser;
import choreo.auto.AutoRoutine;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;
import java.util.HashMap;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * An implementation of {@link choreo.auto.AutoChooser} that works with AdvantageKit.
 *
 * <p>Allows autonomous commands and routines to be registered and selected through an AdvantageKit
 * dashboard chooser.
 *
 * <p>Maintains the currently selected autonomous command and refreshes it when the Driver Station
 * alliance changes while the robot is disabled.
 */
public class LoggedAutoChooser {

  /** Name assigned to the default autonomous option. */
  private static final String DEFAULT_NAME = "Default Auto";

  /** AdvantageKit dashboard chooser responsible for displaying autonomous options. */
  private final LoggedDashboardChooser<String> impl;

  /**
   * Stores autonomous option names and their corresponding command suppliers.
   *
   * <p>Suppliers allow commands to be created when an option is selected, rather than storing a
   * single preconstructed command.
   */
  private final HashMap<String, Supplier<Command>> choices = new HashMap<>();

  /** Tracks the most recently detected Driver Station alliance. */
  private Optional<Alliance> alliance = Optional.empty();

  /** Stores the command associated with the currently selected autonomous option. */
  private Command selectedAuto = Commands.none();

  /**
   * Constructs and initializes the autonomous chooser.
   *
   * <p>Creates the AdvantageKit dashboard chooser, registers its selection-change callback, and
   * establishes a trigger to refresh the selected command whenever the Driver Station alliance
   * changes while the robot is disabled.
   *
   * <p>Also registers the default autonomous option, which executes no commands.
   *
   * @param name Name displayed for the autonomous chooser on the dashboard.
   */
  public LoggedAutoChooser(String name) {
    impl = new LoggedDashboardChooser<>(name);

    impl.onChange(this::onChange);

    // Detects alliance changes and refreshes the selected autonomous command.
    // Only performs this update while the robot is disabled.
    new Trigger(() -> !MatchState.getAlliance().equals(alliance))
        .and(DriverStation::isDisabled)
        .onTrue(
            Commands.runOnce(() -> onChange(impl.get()))
                .ignoringDisable(true)
                .withName("Auto Chooser Alliance Handler"));

    // Registers an empty command as the default autonomous selection.
    choices.put(DEFAULT_NAME, () -> Commands.none());
    impl.addDefaultOption(DEFAULT_NAME, DEFAULT_NAME);
  }

  /**
   * Updates the currently selected autonomous command.
   *
   * <p>Called whenever the dashboard selection changes or the Driver Station alliance changes while
   * disabled.
   *
   * <p>Looks up the selected option in the registered choices map and retrieves its corresponding
   * command using the stored supplier.
   *
   * <p>If the selection is null or has no registered supplier, an empty command is selected
   * instead.
   *
   * @param option Name of the autonomous option selected on the dashboard.
   */
  private void onChange(String option) {

    // Update the stored alliance whenever the selection is refreshed.
    alliance = MatchState.getAlliance();

    if (option == null) {

      selectedAuto = Commands.none();

      return;
    }

    // Retrieve the supplier associated with the selected autonomous option.
    Supplier<Command> supplier = choices.get(option);

    if (supplier == null) {
      DriverStationErrors.reportWarning("No supplier registered for: " + option, false);
      selectedAuto = Commands.none();
      return;
    }

    // Construct and store the newly selected autonomous command.
    selectedAuto = supplier.get();
  }

  /**
   * Adds a Command to the autonomous chooser.
   *
   * <p>Associates an option name with a supplier that creates its corresponding autonomous command.
   * The option is then made available on the dashboard.
   *
   * <p>Returns this instance to allow multiple options to be registered through method chaining.
   *
   * @param name Display name of the autonomous option.
   * @param commandSupplier Supplier responsible for creating the autonomous command.
   * @return This LoggedAutoChooser instance.
   * @see choreo.auto.AutoChooser#addCmd
   */
  public LoggedAutoChooser addCmd(String name, Supplier<Command> commandSupplier) {
    choices.put(name, commandSupplier);
    impl.addOption(name, name);
    return this;
  }

  /**
   * Adds a Choreo AutoRoutine to the autonomous chooser.
   *
   * <p>Converts the supplied AutoRoutine into a WPILib Command and registers it using addCmd().
   *
   * <p>This provides a convenient way to register Choreo routines without manually converting them
   * into commands.
   *
   * @param name Display name of the autonomous routine.
   * @param routineSupplier Supplier responsible for creating the AutoRoutine.
   * @return This LoggedAutoChooser instance.
   * @see choreo.auto.AutoChooser#addRoutine
   */
  public LoggedAutoChooser addRoutine(String name, Supplier<AutoRoutine> routineSupplier) {

    return addCmd(name, () -> routineSupplier.get().cmd());
  }

  /**
   * Returns the command associated with the currently selected autonomous option.
   *
   * <p>The returned command is the one most recently constructed by onChange().
   *
   * @return Currently selected autonomous command.
   * @see choreo.auto.AutoChooser#selectedCommand
   */
  public Command selectedCommand() {
    return selectedAuto;
  }

  /**
   * Returns the name of the currently selected dashboard option.
   *
   * <p>Unlike selectedCommand(), this returns the option's name rather than its associated WPILib
   * Command.
   *
   * @return Name of the selected autonomous option.
   */
  public String getSelected() {
    return impl.get();
  }

  /**
   * Returns the underlying AdvantageKit dashboard chooser.
   *
   * <p>Provides direct access to the LoggedDashboardChooser in case additional dashboard chooser
   * functionality is needed.
   *
   * @return The underlying LoggedDashboardChooser instance.
   */
  public LoggedDashboardChooser<String> getImpl() {
    return impl;
  }

  /**
   * Creates a deferred command that schedules the currently selected auto routine.
   *
   * <p>Uses deferredProxy() so the selected autonomous command is retrieved when this command is
   * initialized, rather than when this method is called.
   *
   * <p>Useful when the autonomous selection may change before the command is actually scheduled.
   *
   * @return A deferred command that runs the currently selected autonomous routine.
   * @see AutoChooser#selectedCommandScheduler
   */
  public Command selectedCommandScheduler() {
    return Commands.deferredProxy(() -> selectedAuto).withName("Autonomous Scheduler");
  }
}
