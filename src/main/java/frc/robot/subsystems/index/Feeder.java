package frc.robot.subsystems.index;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.util.datalog.DataLog;
import org.wpilib.util.datalog.DoubleLogEntry;
import org.wpilib.system.DataLogManager;
import org.wpilib.framework.RobotBase;
import org.wpilib.framework.TimedRobot;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Hardware;
import frc.robot.generated.CompTunerConstants;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

public class Feeder extends SubsystemBase {
  private final double D_TARGET_RPS = 95;
  private final LoggedNetworkBoolean TUNABLE_ENABLE =
      new LoggedNetworkBoolean("Tuning/FeederRPS", false);
  private final LoggedNetworkNumber TARGET_RPS =
      new LoggedNetworkNumber("Tuning/FeederSubsystem/TargetVelocityRPS", D_TARGET_RPS);
  private final VelocityTorqueCurrentFOC velocityRequest =
      new VelocityTorqueCurrentFOC(D_TARGET_RPS); // Rotations/s

  private final TalonFX feedMotor;
  private final FlywheelSim motorSim;

  // Status signals and logging
  private final StatusSignal<AngularVelocity> feederRPS;
  private final DoubleLogEntry statorCurrentLog;
  private final DoubleLogEntry supplyCurrentLog;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Current> supplyCurrent;

  public Feeder() {
    feedMotor = new TalonFX(Hardware.FEEDER_MOTOR_ID, CompTunerConstants.kCANBus);
    feederConfig();
    feedMotor.clearStickyFaults();

    if (RobotBase.isSimulation()) {
      LinearSystem feedMotorSystem =
          Models.angularVelocityFromPhysicalConstants(
              DCMotor.getKrakenX60(1),
              0.001,
              1.0); // TODO: Update to final moment of intertia and gear ratio
      motorSim =
          new FlywheelSim(
              feedMotorSystem, DCMotor.getKrakenX60(1), 1.0); // TODO Update to final gear ratio
    } else {
      motorSim = null;
    }
    feederRPS = feedMotor.getVelocity();
    DataLog log = DataLogManager.getLog();
    statorCurrentLog = new DoubleLogEntry(log, "/FeederLogs/statorCurrent");
    supplyCurrentLog = new DoubleLogEntry(log, "/FeederLogs/supplyCurrent");
    statorCurrent = feedMotor.getStatorCurrent();
    supplyCurrent = feedMotor.getSupplyCurrent();
  }

  public void feederConfig() {
    TalonFXConfigurator cfg = feedMotor.getConfigurator();
    TalonFXConfiguration talonFXConfiguration = new TalonFXConfiguration();

    talonFXConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

    // Setting the motor to brake when not moving
    talonFXConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    // enabling current limits
    talonFXConfiguration.CurrentLimits.StatorCurrentLimit = 120;
    talonFXConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;

    talonFXConfiguration.CurrentLimits.SupplyCurrentLimit = 80;
    talonFXConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
    talonFXConfiguration.CurrentLimits.SupplyCurrentLowerLimit = 0;

    talonFXConfiguration.Slot0.kS = 4.2;
    talonFXConfiguration.Slot0.kA = 0.5;
    talonFXConfiguration.Slot0.kP = 10;

    cfg.apply(talonFXConfiguration);
  }

  public void runVelocity() {
    if (TUNABLE_ENABLE.get()) {
      feedMotor.setControl(velocityRequest.withVelocity(TARGET_RPS.get()));
    } else {
      feedMotor.setControl(velocityRequest.withVelocity(D_TARGET_RPS));
    }
  }

  public void setVelocity(double rps) {
    if (TUNABLE_ENABLE.get()) {
      feedMotor.setControl(velocityRequest.withVelocity(TARGET_RPS.get()));
    } else {
      feedMotor.setControl(velocityRequest.withVelocity(rps));
    }
  }

  public void stopMotor() {
    feedMotor.stopMotor();
  }

  @Override
  public void simulationPeriodic() {
    motorSim.setInput(feedMotor.getSimState().getMotorVoltage());
    motorSim.update(TimedRobot.kDefaultPeriod);
  }

  @Override
  public void periodic() {
    StatusSignal.refreshAll(statorCurrent, supplyCurrent, feederRPS);
    // Log on NT at all times
    Logger.recordOutput("FeederSubsystem/VelocityRPS", feederRPS.getValueAsDouble());
    Logger.recordOutput("FeederSubsystem/StatorCurrent", statorCurrent.getValueAsDouble());
    Logger.recordOutput("FeederSubsystem/supplyCurrent", supplyCurrent.getValueAsDouble());
    // Log stuff
    statorCurrentLog.append(statorCurrent.getValueAsDouble());
    supplyCurrentLog.append(supplyCurrent.getValueAsDouble());
  }
}
