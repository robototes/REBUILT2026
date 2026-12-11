package frc.robot.subsystems.auto.BLine;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Controls;
import frc.robot.Robot;
import frc.robot.Subsystems;
import frc.robot.subsystems.intake.IntakeSubsystem.IntakeMode;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.function.Supplier;

/**
 * Contains reusable commands for controlling robot mechanisms during autonomous.
 *
 * <p>Provides commands for intake operation, launcher operation, launcher stowing, climbing, and
 * shooting on the move (SOTM).
 *
 * <p>These commands can be used independently or combined with BLine autonomous paths and event
 * markers.
 */
public class AutosCommands {

  /** Stores the real-robot BLine launching command for cancellation. */
  public static Command bLineLaunching;

  /** Stores the simulation BLine launching command for cancellation. */
  public static Command bLineSimLaunching;

  /**
   * Determines whether shooting on the move (SOTM) should currently be active.
   *
   * <p>This flag allows autonomous path event markers to enable or disable launcher operation
   * without directly scheduling the launcher command.
   */
  public static AtomicBoolean shouldSOTM = new AtomicBoolean(true);

  /**
   * Creates a one-time command that switches the intake into INTAKE mode.
   *
   * <p>Intended for use as an autonomous event marker when the robot reaches a designated position
   * along a BLine path.
   *
   * @return Command that sets the intake mode to INTAKE when executed.
   */
  public static Command intakeCommand() {

    return Commands.runOnce(() -> Controls.intakeMode = IntakeMode.INTAKE)
        .withName("Auto Intake Command");
  }

  /**
   * Creates a timed autonomous launcher command.
   *
   * <p>Runs launcher aiming and flywheel fuel-check initialization in parallel. The indexer waits
   * until the launcher reaches its target before feeding fuel.
   *
   * <p>Once the specified timeout expires, the launcher is commanded to stow.
   *
   * @param timeout Maximum execution time in seconds.
   * @param s Robot subsystems required for launcher operation.
   * @return Timed launcher command, or an empty command if the robot is in simulation or the
   *     subsystem container is null.
   */
  public static Command launcherCommand(double timeout, Subsystems s) {

    if (s == null || Robot.isSimulation()) {

      return Commands.none();
    }

    return Commands.parallel(
            Commands.runOnce(() -> s.flywheels.resetFuelCheck()),
            s.launcherSubsystem.launcherAimCommand(),
            Commands.waitUntil(() -> s.launcherSubsystem.isAtTarget())
                .andThen(s.indexerSubsystem.runIndexer(() -> s.flywheels.getTargetSpeed())))
        .withTimeout(timeout)
        .andThen(s.launcherSubsystem.rawStowCommand())
        .withName("Auto Launcher Command");
  }

  public static Command launcherCommand(
      double timeout, Subsystems s, Supplier<AtomicBoolean> check) {

    if (s == null || Robot.isSimulation()) {

      return Commands.none();
    }

    return Commands.parallel(
            Commands.runOnce(() -> s.flywheels.resetFuelCheck()),
            s.launcherSubsystem.launcherAimCommand(),
            Commands.waitUntil(() -> s.launcherSubsystem.isAtTarget())
                .andThen(s.indexerSubsystem.runIndexer(() -> s.flywheels.getTargetSpeed())))
        .withTimeout(timeout)
        .andThen(s.launcherSubsystem.rawStowCommand())
        .withName("Auto Launcher Command");
  }
  public static Command SOTMCommand(Subsystems s) {
    bLineLaunching =  launcherCommand(s);
    return bLineLaunching;
  }

  /**
   * Creates an autonomous launcher command without a timeout.
   *
   * <p>Runs launcher aiming and flywheel fuel-check initialization in parallel. The indexer begins
   * feeding fuel once the launcher reaches its target.
   *
   * <p>Unlike the timed overload, this command does not automatically stow the launcher after a
   * specified duration.
   *
   * @param s Robot subsystems required for launcher operation.
   * @return Unlimited launcher command, or an empty command if the launcher or flywheel subsystem
   *     is unavailable.
   */
  public static Command launcherCommand(Subsystems s) {

    if (s.launcherSubsystem != null && s.flywheels != null) {

      return Commands.parallel(
              Commands.runOnce(() -> s.flywheels.resetFuelCheck()),
              s.launcherSubsystem.launcherAimCommand(),
              Commands.waitUntil(() -> s.launcherSubsystem.isAtTarget())
                  .andThen(s.indexerSubsystem.runIndexer(() -> s.flywheels.getTargetSpeed())))
          .withName("Auto Launcher Command");
    }

    return Commands.none();
  }

  /**
   * Creates a command that stows the launcher.
   *
   * <p>Checks whether the launcher subsystem exists before requesting its stow command.
   *
   * @param s Robot subsystems containing the launcher.
   * @return Launcher stow command, or an empty command if the launcher subsystem is unavailable.
   */
  public static Command stowCommand(Subsystems s) {

    return s.launcherSubsystem != null ? s.launcherSubsystem.rawStowCommand() : Commands.none();
  }

  /**
   * Creates the autonomous climbing command.
   *
   * <p>Currently serves as a placeholder because autonomous climbing behavior has not yet been
   * implemented.
   *
   * @return Empty command named "Auto Climb Command".
   */
  public static Command climbCommand() {

    return Commands.none().withName("Auto Climb Command");
  }

  /**
   * Cancels the currently stored BLine launching command.
   *
   * <p>Selects the simulation or real-robot launcher command depending on the current runtime
   * environment.
   *
   * @param s Robot subsystem container. If null, cancellation is skipped.
   */
 public static void cancelCommand(Subsystems s) {

  if (s == null) return;

  if (bLineLaunching != null) {
    CommandScheduler.getInstance().cancel(bLineLaunching);
    bLineLaunching = null;
  }
}

  /**
   * Creates a command that manages shooting on the move (SOTM).
   *
   * <p>Initially waits until shouldSOTM becomes true. Once enabled, the launcher command begins
   * running.
   *
   * <p>The command continues until shouldSOTM becomes false, at which point the active launcher
   * command is interrupted.
   *
   * <p>This allows BLine event markers to control when SOTM is enabled and disabled.
   *
   * @param s Robot subsystems required for launcher operation.
   * @return Command that manages launcher operation based on the SOTM flag.
   */
}
