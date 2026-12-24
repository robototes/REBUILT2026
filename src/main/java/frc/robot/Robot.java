// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleState;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.net.WebServer;
import org.wpilib.util.datalog.DataLog;
import org.wpilib.system.DataLogManager;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Filesystem;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.livewindow.LiveWindow;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.Subsystems.SubsystemConstants;
import frc.robot.sensors.LEDSubsystem;
import frc.robot.sim.ShowVisionOnField;
import frc.robot.sim.SimWrapper;
import frc.robot.subsystems.auto.BLine.Autos;
import frc.robot.subsystems.auto.BLine.BLinesField;
import frc.robot.util.AllianceUtils;
import frc.robot.util.BuildInfo;
import frc.robot.util.DriveStateNtLogger;
import frc.robot.util.DriveStateSignalLogger;
import frc.robot.util.GCMonitor;
import frc.robot.util.HubShiftUtil;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.robotType.RobotMode;
import frc.robot.util.simulation.RobotSim;
import frc.robot.util.tuning.LauncherConstants;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedPowerDistribution;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends LoggedRobot {

  private final Controls controls;
  public final Subsystems subsystems;
  private final int APRILTAG_PIPELINE = 0;
  private final int THROTTLE_ON = 150;
  private final int THROTTLE_OFF = 0;
  private final double MAX_TIME_RECORD = 165;
  private final double LL_IMU_CORRECTION_RATE = 0.1;
  private final RobotSim robotSim;
  private final LoggedMechanism2d mechanismRobot;
  private final SimWrapper m_simWrapper;
  private final LoggedNetworkBoolean autoModeResetsGroundTruth =
      new LoggedNetworkBoolean("Auto-mode resets Ground Truth", true);
  private static final double BROWNOUT_VOLTAGE = 7.0;
  private static final double DATA_LOG_FLUSH_PERIOD_S = 1.0 / 14.0; // 14 Hz flush
  private final DriveStateNtLogger driveBaseSim;
  private final DriveStateSignalLogger logger;
  private Runnable autoSmartDashboardUpdate;
  private final Timer autoSmartDashboardTimer = new Timer();
  private static final double UPDATE_RATE = 0.05;
  public static Autos autos;
  public static BLinesField field = new BLinesField();

  // Cached time for robot.periodic()
  private double LAST_TIME = 0;
  public static RobotMode currentMode =
      Robot.isReal()
          ? RobotMode.REAL
          : (System.getProperty("replay") != null ? RobotMode.REPLAY : RobotMode.SIM);

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  protected Robot() {
    Logger.recordMetadata("Robototes", "REBUILT2026"); // Set a metadata value

    // Need to put solution here for REPLAY
    if (currentMode != RobotMode.REPLAY) {
      Logger.addDataReceiver(new WPILOGWriter()); // Log to a USB stick ("/U/logs")
      Logger.addDataReceiver(new NT4Publisher()); // Publish data to NetworkTables
      LoggedPowerDistribution.getInstance(Hardware.PDH_ID, PowerDistribution.ModuleType.kRev);
    } else {
      // NOTE: FOR REPLAY
      setUseTiming(false); // Run as fast as possible
      String logPath =
          LogFileUtil
              .findReplayLog(); // Pull the replay log from AdvantageScope (or prompt the user)
      Logger.setReplaySource(new WPILOGReader(logPath)); // Read replay log
      Logger.addDataReceiver(
          new WPILOGWriter(
              LogFileUtil.addPathSuffix(logPath, "_sim"))); // Save outputs to a new log
    }

    Logger.start(); // Start logging! No more data receivers, replay sources, or metadata values may
    // be added.
    // Instantiate our RobotContainer.  This will perform all our button bindings, and put our
    // autonomous chooser on the dashboard.

    // logging
    if (RobotBase.isReal()) {
      DataLogManager.start("", "", DATA_LOG_FLUSH_PERIOD_S);
      DriverStation.startDataLog(DataLogManager.getLog(), true);
    }
    LiveWindow.disableAllTelemetry();
    BuildInfo.logBuildInfo();
    // Start GC monitor to count garbage collections and publish to SmartDashboard
    frc.robot.util.GCMonitor.start();

    // Set brownout Voltage
    RobotController.setBrownoutVoltage(BROWNOUT_VOLTAGE);

    // Loads the field layout before auto  to prevent any delay
    AllianceUtils.getHubTranslation2d();
    mechanismRobot = new LoggedMechanism2d(UnitConversions.inchesToMeters(30), UnitConversions.inchesToMeters(24));
    Logger.recordOutput("Mechanism2d", mechanismRobot);
    subsystems = new Subsystems(mechanismRobot);
    autos = new Autos();
    autos.init(subsystems);
    autos.configure(subsystems);

    // $VISIONSIM - Wrapper for sim features
    if (Robot.isSimulation()) {
      m_simWrapper = new SimWrapper(subsystems.drivebaseSubsystem, this::resetRobotPose);
    } else {
      m_simWrapper = null;
    }

    // $VISIONSIM - Wrapper for sim features
    if (Robot.isSimulation() && m_simWrapper != null) {
      ShowVisionOnField showVisionOnField =
          new ShowVisionOnField(null, m_simWrapper.getSimDebugField());
      if (subsystems.visionSubsystem != null) {
        subsystems.visionSubsystem.setShowVisionOnField(showVisionOnField);
      }
    }

    controls = new Controls(subsystems, m_simWrapper);

    /*if (DRIVEBASE_ENABLED) {
      AutoBuilderConfig.buildAuto(subsystems.drivebaseSubsystem, false);
    }
    AutoLogic.init(subsystems); */
    if (Robot.isSimulation()) {
      robotSim = new RobotSim(subsystems.drivebaseSubsystem);
    } else {
      robotSim = null;
    }
    CommandScheduler.getInstance()
        .onCommandInitialize(
            command -> DataLogManager.log("Command initialized: " + command.getName()));
    CommandScheduler.getInstance()
        .onCommandInterrupt(
            (command, interruptor) ->
                DataLogManager.log(
                    "Command interrupted: "
                        + command.getName()
                        + "; Cause: "
                        + interruptor.map(cmd -> cmd.getName()).orElse("<none>")));
    CommandScheduler.getInstance()
        .onCommandFinish(command -> DataLogManager.log("Command finished: " + command.getName()));

    Map<String, Integer> commandCounts = new HashMap<>();
    BiConsumer<Command, Boolean> logCommandFunction =
        (Command command, Boolean active) -> {
          String name = command.getName();
          int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
          commandCounts.put(name, count);
          Logger.recordOutput(
              "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()), active);
          Logger.recordOutput("CommandsAll/" + name, count > 0);
        };
    CommandScheduler.getInstance()
        .onCommandInitialize((Command command) -> logCommandFunction.accept(command, true));
    CommandScheduler.getInstance()
        .onCommandFinish((Command command) -> logCommandFunction.accept(command, false));
    CommandScheduler.getInstance()
        .onCommandInterrupt((Command command) -> logCommandFunction.accept(command, false));

    if (SubsystemConstants.DRIVEBASE_ENABLED) {
      // AutoLogic.initCommandsAndPaths(false);
      autoSmartDashboardUpdate = field.initSmartDashBoard(() -> "Field", 0, 0, autos);
      autoSmartDashboardTimer.start();

      //   AutoLogic.initAdvantageKit();
      //  CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }
    WebServer.start(5800, Filesystem.getDeployDirectory().getPath());

    logger = new DriveStateSignalLogger();
    subsystems.drivebaseSubsystem.registerTelemetry(logger::telemeterize);
    driveBaseSim = logger.DrivebaseSim(Controls.MaxSpeed);

    // Explicitly register struct schemas with the DataLog
    if (RobotBase.isReal()) {
      DataLog log = DataLogManager.getLog();
      log.addSchema(Pose2d.struct);
      log.addSchema(Pose3d.struct);
      log.addSchema(ChassisVelocities.struct);
      log.addSchema(SwerveModuleState.struct);
      log.addSchema(SwerveModulePosition.struct);
    }
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and test.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Resume logging every X seconds
    double time = Timer.getMonotonicTimestamp();
    if (time - LAST_TIME >= 1) {
      LAST_TIME = time;
      DataLogManager.getLog().resume();
    }

    // $VISIONSIM - Wrapper for sim features
    if (Robot.isSimulation() && m_simWrapper != null) {
      // NOTE: We run the vision period FIRST in robotPeriodic, since it updates
      // NetworkTables with the limelight data, in-case any code in this loop
      // needs that info and doesnt want it delayed 20ms.
      m_simWrapper.robotPeriodic();
    }

    if (subsystems.visionSubsystem != null && subsystems.drivebaseSubsystem != null) {
      subsystems.visionSubsystem.update();
    }
    // var robotState = subsystems.drivebaseSubsystem.getState();
    // LauncherConstants.update(robotState.Pose, subsystems.drivebaseSubsystem);

    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    if (autoSmartDashboardTimer.advanceIfElapsed(UPDATE_RATE)) {
      autoSmartDashboardUpdate.run();
    }
    CommandScheduler.getInstance().run();
    driveBaseSim.update();

    LauncherConstants.UpdateNT(subsystems.drivebaseSubsystem.getState().Pose);

    Logger.recordOutput("GCCount", GCMonitor.getGcCount());
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledStart() {
    CommandScheduler.getInstance().cancelAll();
    if (subsystems.visionSubsystem != null) {
      if (subsystems.visionSubsystem.limelightaOnline) {
        LimelightHelpers.SetThrottle(Hardware.LIMELIGHT_A, THROTTLE_ON);
      }
      if (subsystems.visionSubsystem.limelightbOnline) {
        LimelightHelpers.SetThrottle(Hardware.LIMELIGHT_B, THROTTLE_ON);
      }
      if (subsystems.visionSubsystem.limelightcOnline) {
        LimelightHelpers.SetThrottle(Hardware.LIMELIGHT_C, THROTTLE_ON);
      }
    }
    if (subsystems.turretSubsystem != null) {
      subsystems.turretSubsystem.coastTurret();
    }
    CommandScheduler.getInstance()
        .cancelAll(); // Prevent auto commands from persisting past auto or during testing.
    Controls.turretKillActive = false;
  }

  @Override
  public void disabledEnd() {
    if (subsystems.visionSubsystem != null) {
      if (subsystems.visionSubsystem.limelightaOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_A, false);
      }
      if (subsystems.visionSubsystem.limelightbOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_B, false);
      }
      if (subsystems.visionSubsystem.limelightcOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_C, false);
      }
    }

    if (subsystems.turretSubsystem != null) {
      subsystems.turretSubsystem.brakeTurret();
    }

    // Zero hood before moving to autonomous or teleop
    if (subsystems.hood != null) {
      if (subsystems.hood.isHoodZeroed()) {
        subsystems.hood.setHoodPosition(0);
      } else {
        DriverStationErrors.reportWarning(
            "Attempted to set hood position although it hasn't been zeroed", false);
      }
    }
  }

  @Override
  public void disabledPeriodic() {
    if (subsystems.visionSubsystem != null) {
      if (subsystems.visionSubsystem.limelightaOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_A, true);
        LimelightHelpers.setRewindEnabled(Hardware.LIMELIGHT_A, true);
      }
      if (subsystems.visionSubsystem.limelightbOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_B, true);
        LimelightHelpers.setRewindEnabled(Hardware.LIMELIGHT_B, true);
      }
      if (subsystems.visionSubsystem.limelightcOnline) {
        setupLimelightForAprilTags(Hardware.LIMELIGHT_C, true);
        LimelightHelpers.setRewindEnabled(Hardware.LIMELIGHT_C, true);
      }
    }
  }

  /** This autonomous runs the autonomous command selected by your {@link RobotContainer} class. */
  @Override
  public void autonomousStart() {

    subsystems.ledSubsystem.setMode(LEDSubsystem.LEDMode.RAINBOW);
    if (autos.selectedCommand() != null) {
      if (Robot.isSimulation()) {
        robotSim.resetFuelSim();
      }

      // CommandScheduler.getInstance().schedule(AutoLogic.getSelectedAuto());
      /*
       * Initialize odometry and camera yaw at the transformed B-line start.
       * The path command applies the same transforms when it begins after the delay.
       */
      Pose2d startingPose = autos.getSelectedAutoStartingPoseForAlliance();
      subsystems.drivebaseSubsystem.resetPose(startingPose);
      if (m_simWrapper != null && autoModeResetsGroundTruth.get()) {
        m_simWrapper.resetSimPose(startingPose);
      }
      CommandScheduler.getInstance().schedule(autos.selectedCommand());
      double initialYaw = startingPose != null ? startingPose.getRotation().getDegrees() : 0.0;
      if (subsystems.visionSubsystem != null) {
        if (subsystems.visionSubsystem.limelightaOnline) {
          supplyRobotYawToLimelight(Hardware.LIMELIGHT_A, initialYaw);
        }
        if (subsystems.visionSubsystem.limelightbOnline) {
          supplyRobotYawToLimelight(Hardware.LIMELIGHT_B, initialYaw);
        }
        if (subsystems.visionSubsystem.limelightcOnline) {
          supplyRobotYawToLimelight(Hardware.LIMELIGHT_C, initialYaw);
        }
      }
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {
    supplyYawToAllLimelights();
  }

  @Override
  public void teleopStart() {
    CommandScheduler.getInstance().cancelAll();
    // This makes sure that the autonomous stops running when
    // teleop starts running. If you want the autonomous to
    // continue until interrupted by another command, remove
    // this line or comment it out.

    if (subsystems.visionSubsystem != null) {
      subsystems.visionSubsystem.update();
    }
    subsystems.ledSubsystem.setMode(LEDSubsystem.LEDMode.DEFAULT);
    HubShiftUtil.initialize();
  }

  @Override
  public void teleopPeriodic() {
    supplyYawToAllLimelights();
  }

  /** This function is called once when teleop mode is exited. */
  @Override
  public void teleopEnd() {
    limelightsRecord();
  }

  @Override
  public void utilityStart() {
    // Cancels all running commands at the start of test mode.
    CommandScheduler.getInstance().cancelAll();
  }

  /** This function is called periodically during test mode. */
  @Override
  public void utilityPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationStart() {
    subsystems.hood.zero();
  }

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    // $VISIONSIM - Wrapper for sim features
    if (m_simWrapper != null) {
      m_simWrapper.simulationPeriodic();
    }

    robotSim.updateFuelSim();
  }

  private void setupLimelightForAprilTags(String limelightName, boolean isEnteringDisabled) {
    if (isEnteringDisabled) {

      // seed internal limelight imu for mt2
      LimelightHelpers.SetIMUAssistAlpha(limelightName, LL_IMU_CORRECTION_RATE);
      LimelightHelpers.SetIMUMode(limelightName, 0);
      LimelightHelpers.setPipelineIndex(limelightName, APRILTAG_PIPELINE);

    } else {
      // get rid of throttle to get rid of throttle "glazing"
      LimelightHelpers.SetThrottle(limelightName, THROTTLE_OFF);
      // Limelight Use internal IMU + external IMU
      LimelightHelpers.SetIMUMode(limelightName, 0);
    }
  }

  private void supplyYawToAllLimelights() {
    if (subsystems.visionSubsystem != null && subsystems.drivebaseSubsystem != null) {
      double heading = subsystems.drivebaseSubsystem.getState().Pose.getRotation().getDegrees();
      if (subsystems.visionSubsystem.limelightaOnline) {
        supplyRobotYawToLimelight(Hardware.LIMELIGHT_A, heading);
      }
      if (subsystems.visionSubsystem.limelightbOnline) {
        supplyRobotYawToLimelight(Hardware.LIMELIGHT_B, heading);
      }
      if (subsystems.visionSubsystem.limelightcOnline) {
        supplyRobotYawToLimelight(Hardware.LIMELIGHT_C, heading);
      }
    }
  }

  public void limelightsRecord() {
    if (subsystems.visionSubsystem != null) {
      if (subsystems.visionSubsystem.limelightaOnline) {
        LimelightHelpers.triggerRewindCapture(Hardware.LIMELIGHT_A, MAX_TIME_RECORD);
      }
      if (subsystems.visionSubsystem.limelightbOnline) {
        LimelightHelpers.triggerRewindCapture(Hardware.LIMELIGHT_B, MAX_TIME_RECORD);
      }
      if (subsystems.visionSubsystem.limelightcOnline) {
        LimelightHelpers.triggerRewindCapture(Hardware.LIMELIGHT_C, MAX_TIME_RECORD);
      }
    }
  }

  private void supplyRobotYawToLimelight(String limelightName, double heading) {
    LimelightHelpers.SetRobotOrientation(limelightName, heading, 0, 0, 0, 0, 0);
  }

  /** Only used in simulation to reset robot pose */
  private void resetRobotPose(Pose2d pose) {
    if (Robot.isSimulation()) {
      DataLogManager.log("Robot pose reset to: " + pose);

      subsystems.drivebaseSubsystem.resetPose(pose);

      // $VISIONSIM - Clean reset
      m_simWrapper.resetSimPose(pose);
    }
  }
}
