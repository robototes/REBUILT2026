package frc.robot.subsystems.index;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.LinearSystem;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Hardware;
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

  private final TalonFX spindexerMotor;
  private final FlywheelSim motorSim;
  private static final double GEAR_RATIO = (52.0 / 12.0) * (52.0 / 18.0);

  private final SpindexerIO io;
  private final SpindexerIOInputsAutoLogged inputs;

  public Spindexer() {
    spindexerMotor = new TalonFX(Hardware.SPINDEXER_MOTOR_ID);
    spindexerConfig();
    spindexerMotor.clearStickyFaults();
    io = new SpindexerIOTalonFX(spindexerMotor);
    inputs = new SpindexerIOInputsAutoLogged();

    if (RobotBase.isSimulation()) {
      LinearSystem spindexerMotorSystem =
          LinearSystemId.createFlywheelSystem(DCMotor.getKrakenX60(1), 0.001, GEAR_RATIO);
      motorSim = new FlywheelSim(spindexerMotorSystem, DCMotor.getKrakenX60(1), GEAR_RATIO);
    } else {
      motorSim = null;
    }
  }

  public void spindexerConfig() {
    TalonFXConfigurator cfg = spindexerMotor.getConfigurator();
    TalonFXConfiguration talonFXConfiguration = new TalonFXConfiguration();

    talonFXConfiguration.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    talonFXConfiguration.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    talonFXConfiguration.CurrentLimits.StatorCurrentLimit = 50;
    talonFXConfiguration.CurrentLimits.StatorCurrentLimitEnable = true;
    talonFXConfiguration.CurrentLimits.SupplyCurrentLimit = 30;
    talonFXConfiguration.CurrentLimits.SupplyCurrentLimitEnable = true;
    talonFXConfiguration.CurrentLimits.SupplyCurrentLowerLimit = 0;
    talonFXConfiguration.Slot0.kA = 0.5;
    talonFXConfiguration.Slot0.kS = 2.2;
    talonFXConfiguration.Slot0.kP = 10;

    cfg.apply(talonFXConfiguration);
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
    Logger.processInputs("Spindexer", inputs);

    SmartDashboard.putNumber("SpindexerSubsystem/VelocityRPS", inputs.velocityRPS);
  }
}
