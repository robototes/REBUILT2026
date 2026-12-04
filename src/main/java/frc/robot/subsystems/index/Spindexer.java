package frc.robot.subsystems.index;

import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Spindexer extends SubsystemBase {
  private static final double D_TARGET_RPS = 70;
  private static final double D_TARGET_ACCEL = 1000;
  private final LoggedNetworkBoolean TUNABLE_ENABLE =
      new LoggedNetworkBoolean("Tuning/TuneSpindexer", false);
  private final LoggedNetworkNumber TARGET_ACCEL =
      new LoggedNetworkNumber("Tuning/SpindexerSubsystem/TargetAccelRPS", D_TARGET_ACCEL);
  private final LoggedNetworkNumber TARGET_RPS =
      new LoggedNetworkNumber("Tuning/SpindexerSubsystem/TargetVelocityRPS", D_TARGET_RPS);

  private final SpindexerIO io;
  private final SpindexerIO.SpindexerIOInputs inputs = new SpindexerIO.SpindexerIOInputs();

  private final FlywheelSim motorSim;
  private static final double GEAR_RATIO = (52 / 12) * (52 / 18);

  // Logs
  private final DoubleLogEntry velocityLog;
  private final DoubleLogEntry statorCurrentLog;
  private final DoubleLogEntry supplyCurrentLog;

  public Spindexer() {
    io = new SpindexerIOTalonFX();

    if (RobotBase.isSimulation()) {
      LinearSystem spindexerMotorSystem =
          LinearSystemId.createFlywheelSystem(
              DCMotor.getKrakenX60(1), 0.001, GEAR_RATIO);
      motorSim = new FlywheelSim(spindexerMotorSystem, DCMotor.getKrakenX60(1), GEAR_RATIO);
    } else {
      motorSim = null;
    }

    // Instantiate log variables
    DataLog log = DataLogManager.getLog();
    velocityLog = new DoubleLogEntry(log, "Indexer/Spindexer/VelocityRPS");
    statorCurrentLog = new DoubleLogEntry(log, "Indexer/Spindexer/StatorCurrentAmps");
    supplyCurrentLog = new DoubleLogEntry(log, "Indexer/Spindexer/SupplyCurrentAmps");
  }

  public void runVelocity() {
    if (TUNABLE_ENABLE.get()) {
      io.setVelocity(TARGET_RPS.get(), TARGET_ACCEL.get());
    } else {
      io.setVelocity(D_TARGET_RPS, D_TARGET_ACCEL);
    }
  }

  public void setVelocity(double rps) {
    if (TUNABLE_ENABLE.get()) {
      io.setVelocity(TARGET_RPS.get(), TARGET_ACCEL.get());
    } else {
      io.setVelocity(rps, D_TARGET_ACCEL);
    }
  }

  public void stopMotor() {
    io.stop();
  }

  @Override
  public void simulationPeriodic() {
    motorSim.setInputVoltage(io.getSimMotorVoltage());
    motorSim.update(TimedRobot.kDefaultPeriod); // every 20 ms
    io.setSimRotorVelocity(motorSim.getAngularVelocityRPM() / 60.0 * GEAR_RATIO);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    SmartDashboard.putNumber("SpindexerSubsystem/VelocityRPS", inputs.velocityRPS);

    Logger.recordOutput("Indexer/Spindexer/VelocityRPS", inputs.velocityRPS);
    Logger.recordOutput("Indexer/Spindexer/StatorCurrentAmps", inputs.statorCurrentAmps);
    Logger.recordOutput("Indexer/Spindexer/SupplyCurrentAmps", inputs.supplyCurrentAmps);

    velocityLog.append(inputs.velocityRPS);
    statorCurrentLog.append(inputs.statorCurrentAmps);
    supplyCurrentLog.append(inputs.supplyCurrentAmps);
  }
}
