package frc.robot;

import static frc.robot.Subsystems.SubsystemConstants.BLOCKER_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.DRIVEBASE_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.FEEDER_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.FLYWHEELS_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.HOOD_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.INDEXER_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.INTAKE_ARM_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.INTAKE_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.INTAKE_ROLLERS_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.LAUNCHER_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.LEDS_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.SPINDEXER_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.TURRET_ENABLED;
import static frc.robot.Subsystems.SubsystemConstants.VISION_ENABLED;

import frc.robot.generated.CompTunerConstants;
import frc.robot.sensors.LEDSubsystem;
import frc.robot.subsystems.Blocker;
import frc.robot.subsystems.drivebase.CommandSwerveDrivetrain;
import frc.robot.subsystems.index.Feeder;
import frc.robot.subsystems.index.IndexerSubsystem;
import frc.robot.subsystems.index.Spindexer;
import frc.robot.subsystems.intake.IntakePivot;
import frc.robot.subsystems.intake.IntakeRollers;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.launcher.Flywheels;
import frc.robot.subsystems.launcher.Hood;
import frc.robot.subsystems.launcher.LauncherSubsystem;
import frc.robot.subsystems.launcher.TurretSubsystem;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionSubsystem;
import frc.robot.util.robotType.RobotMode;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;

public class Subsystems {
  public static class SubsystemConstants {
    // <SUBSYSTEM>_ENABLED constants go here

    public static final boolean DRIVEBASE_ENABLED = true;
    public static final boolean INTAKE_ROLLERS_ENABLED = true;
    public static final boolean INTAKE_ARM_ENABLED = true;
    public static final boolean VISION_ENABLED = true;
    public static final boolean SPINDEXER_ENABLED = true;
    public static final boolean FEEDER_ENABLED = true;
    public static final boolean FLYWHEELS_ENABLED = true;
    public static final boolean HOOD_ENABLED = true;
    public static final boolean TURRET_ENABLED = true;
    public static final boolean INTAKE_ENABLED = INTAKE_ARM_ENABLED && INTAKE_ROLLERS_ENABLED;
    public static final boolean LAUNCHER_ENABLED =
        HOOD_ENABLED && FLYWHEELS_ENABLED && TURRET_ENABLED;
    public static final boolean INDEXER_ENABLED = SPINDEXER_ENABLED && FEEDER_ENABLED;
    public static final boolean LEDS_ENABLED = true;
    public static final boolean BLOCKER_ENABLED = true;
  }

  // Subsystems go here
  public final CommandSwerveDrivetrain drivebaseSubsystem;
  public final LauncherSubsystem launcherSubsystem;
  public final VisionSubsystem visionSubsystem;
  public final Flywheels flywheels;
  public final Hood hood;
  public final Spindexer spindexerSubsystem;
  public final Feeder feederSubsystem;
  public final IntakeRollers intakeRollers;
  public final IntakePivot intakePivot;
  public final IntakeSubsystem intakeSubsystem;
  public final TurretSubsystem turretSubsystem;
  public final IndexerSubsystem indexerSubsystem;
  public final LEDSubsystem ledSubsystem;
  public final Blocker blocker;

  public Subsystems(LoggedMechanism2d mechanism2d) {
    // Initialize subsystems here (don't forget to check if they're enabled!)
    // Add specification for bonk, Enum? get team number?

    // Pattern is

    // if (SUBSYSTEM_ENABLED){
    //   subsystem = new SubsystemName();
    // } else {
    //   subsystem = null;
    // }

    if (DRIVEBASE_ENABLED) {
      drivebaseSubsystem = CompTunerConstants.createDrivetrain();
    } else {
      drivebaseSubsystem = null;
    }

    if (VISION_ENABLED && DRIVEBASE_ENABLED) {
      VisionIO[] visionIO =
          (Robot.currentMode == RobotMode.REPLAY)
              ? new VisionIO[] {new VisionIO() {}, new VisionIO() {}, new VisionIO() {}}
              : new VisionIO[] {
                new VisionIOLimelight(Hardware.LIMELIGHT_A),
                new VisionIOLimelight(Hardware.LIMELIGHT_B),
                new VisionIOLimelight(Hardware.LIMELIGHT_C)
              };
      visionSubsystem = new VisionSubsystem(drivebaseSubsystem, visionIO);
    } else {
      visionSubsystem = null;
    }

    if (TURRET_ENABLED) {
      turretSubsystem = new TurretSubsystem(drivebaseSubsystem);
    } else {
      turretSubsystem = null;
    }

    if (FLYWHEELS_ENABLED) {
      flywheels = new Flywheels();
    } else {
      flywheels = null;
    }

    if (HOOD_ENABLED) {
      hood = new Hood();
    } else {
      hood = null;
    }

    if (LAUNCHER_ENABLED) {
      launcherSubsystem = new LauncherSubsystem(this);
    } else {
      launcherSubsystem = null;
    }

    if (SPINDEXER_ENABLED) {
      spindexerSubsystem = new Spindexer();
    } else {
      spindexerSubsystem = null;
    }

    if (FEEDER_ENABLED) {
      feederSubsystem = new Feeder();
    } else {
      feederSubsystem = null;
    }

    if (INDEXER_ENABLED) {
      indexerSubsystem = new IndexerSubsystem(feederSubsystem, spindexerSubsystem);
    } else {
      indexerSubsystem = null;
    }

    if (INTAKE_ROLLERS_ENABLED) {
      intakeRollers = new IntakeRollers();
    } else {
      intakeRollers = null;
    }

    if (INTAKE_ARM_ENABLED) {
      intakePivot = new IntakePivot();
    } else {
      intakePivot = null;
    }

    if (INTAKE_ENABLED) {
      intakeSubsystem = new IntakeSubsystem(intakePivot, intakeRollers);
    } else {
      intakeSubsystem = null;
    }
    if (BLOCKER_ENABLED) {
      blocker = new Blocker();
    } else {
      blocker = null;
    }

    if (LEDS_ENABLED) {
      ledSubsystem = new LEDSubsystem();
    } else {
      ledSubsystem = null;
    }
<<<<<<< HEAD

    if (INTAKE_ARM_ENABLED) {
      intakePivot = new IntakePivot();
    } else {
      visionSubsystem = null;
    }

    if (BLOCKER_ENABLED) {
      blocker = new Blocker();
    } else {
      blocker = null;
    }
=======
>>>>>>> origin
  }
}
