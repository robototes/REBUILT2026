package frc.robot.util;

import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructArrayPublisher;
import org.wpilib.networktables.StructPublisher;
import org.wpilib.util.Color;
import org.wpilib.util.Color8Bit;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;

public class DriveStateNtLogger {
  private final NetworkTableInstance inst = NetworkTableInstance.getDefault();
  private final DriveStateSignalLogger telem;
  private final double MaxSpeed;

  /* Robot swerve drive state */
  private final NetworkTable driveStateTable = inst.getTable("DriveState");

  // This correctly publishes as a Struct, completely avoiding the race condition
  private final StructPublisher<Pose2d> drivePose =
      driveStateTable.getStructTopic("Pose", Pose2d.struct).publish();

  private final StructPublisher<ChassisVelocities> driveSpeeds =
      driveStateTable.getStructTopic("Speeds", ChassisVelocities.struct).publish();
  private final StructArrayPublisher<SwerveModuleVelocity> driveModuleStates =
      driveStateTable.getStructArrayTopic("ModuleStates", SwerveModuleVelocity.struct).publish();
  private final StructArrayPublisher<SwerveModuleVelocity> driveModuleTargets =
      driveStateTable.getStructArrayTopic("ModuleTargets", SwerveModuleVelocity.struct).publish();
  private final StructArrayPublisher<SwerveModulePosition> driveModulePositions =
      driveStateTable.getStructArrayTopic("ModulePositions", SwerveModulePosition.struct).publish();
  private final DoublePublisher driveTimestamp =
      driveStateTable.getDoubleTopic("Timestamp").publish();
  private final DoublePublisher driveOdometryFrequency =
      driveStateTable.getDoubleTopic("OdometryFrequency").publish();

  /* Mechanisms to represent the swerve module states */
  private final LoggedMechanism2d[] m_moduleMechanisms =
      new LoggedMechanism2d[] {
        new LoggedMechanism2d(1, 1),
        new LoggedMechanism2d(1, 1),
        new LoggedMechanism2d(1, 1),
        new LoggedMechanism2d(1, 1),
      };
  /* A direction and length changing ligament for speed representation */
  private final LoggedMechanismLigament2d[] m_moduleSpeeds =
      new LoggedMechanismLigament2d[] {
        m_moduleMechanisms[0]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new LoggedMechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[1]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new LoggedMechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[2]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new LoggedMechanismLigament2d("Speed", 0.5, 0)),
        m_moduleMechanisms[3]
            .getRoot("RootSpeed", 0.5, 0.5)
            .append(new LoggedMechanismLigament2d("Speed", 0.5, 0)),
      };
  /* A direction changing and length constant ligament for module direction */
  private final LoggedMechanismLigament2d[] m_moduleDirections =
      new LoggedMechanismLigament2d[] {
        m_moduleMechanisms[0]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(
                new LoggedMechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        m_moduleMechanisms[1]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(
                new LoggedMechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        m_moduleMechanisms[2]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(
                new LoggedMechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
        m_moduleMechanisms[3]
            .getRoot("RootDirection", 0.5, 0.5)
            .append(
                new LoggedMechanismLigament2d("Direction", 0.1, 0, 0, new Color8Bit(Color.WHITE))),
      };

  public DriveStateNtLogger(DriveStateSignalLogger telemetry, double MaxSpeed) {
    this.MaxSpeed = MaxSpeed;
    this.telem = telemetry;
    /* Telemeterize the module states to a Mechanism2d */
    for (int i = 0; i < 4; ++i) {
      Logger.recordOutput("Drive/Module " + i, m_moduleMechanisms[i]);
    }
    // Legacy double[] publisher has been removed entirely
  }

  // should be updated periodically in robot.periodic()
  public void update() {
    SwerveDriveState state = telem.returnDriveState();
    // null check
    if (state == null) {
      return;
    }

    for (int i = 0; i < 4; ++i) {
      m_moduleSpeeds[i].setAngle(state.ModuleVelocities[i].angle);
      m_moduleDirections[i].setAngle(state.ModuleVelocities[i].angle);
      m_moduleSpeeds[i].setLength(state.ModuleVelocities[i].velocity / (2 * MaxSpeed));
    }

    /* Telemeterize the swerve drive state */
    drivePose.set(state.Pose);
    driveSpeeds.set(state.Velocity);
    driveModuleStates.set(state.ModuleVelocities);
    driveModuleTargets.set(state.ModuleTargets);
    driveModulePositions.set(state.ModulePositions);
    driveTimestamp.set(state.Timestamp);
    driveOdometryFrequency.set(state.OdometryPeriod == 0 ? 0 : 1.0 / state.OdometryPeriod);
    for (int i = 0; i < 4; ++i) {
      Logger.recordOutput("Drive/Module " + i, m_moduleMechanisms[i]);
    }
  }
}
