package frc.robot.subsystems.index;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfigurator;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Hardware;
import frc.robot.util.robotType.RobotType;
import java.util.Objects;

public class SpindexerIOTalonFX implements SpindexerIO {

  private static final int MAX_APPLY_CONFIG_ATTEMPTS = 5;
  private static final double MAX_APPLY_CONFIG_TIMEOUT = 0.1; // seconds

  private final TalonFX spindexerMotor;
  private final VelocityTorqueCurrentFOC velocityRequest = new VelocityTorqueCurrentFOC(0.0);
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Current> statorCurrentSignal;
  private final StatusSignal<Current> supplyCurrentSignal;

  public SpindexerIOTalonFX() {
    spindexerMotor = new TalonFX(Hardware.SPINDEXER_MOTOR_ID);
    velocitySignal = spindexerMotor.getVelocity();
    statorCurrentSignal = spindexerMotor.getStatorCurrent();
    supplyCurrentSignal = spindexerMotor.getSupplyCurrent();
    configureMotor();
    spindexerMotor.clearStickyFaults();
  }

  private void configureMotor() {
    TalonFXConfigurator cfg = spindexerMotor.getConfigurator();
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.MotorOutput.Inverted =
        RobotType.isComp()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;

    config.CurrentLimits.StatorCurrentLimit = 50;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = 30;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit = 0;
    config.Slot0.kA = 0.5;
    config.Slot0.kS = 2.2;
    config.Slot0.kP = 10;

    applyConfig(cfg, config);
  }

  private void applyConfig(TalonFXConfigurator cfg, TalonFXConfiguration config) {
    StatusCode status = StatusCode.StatusCodeNotInitialized;
    for (int i = 0; i < MAX_APPLY_CONFIG_ATTEMPTS; i++) {
      status = cfg.apply(config, MAX_APPLY_CONFIG_TIMEOUT);
      if (status.isOK()) {
        DataLogManager.log(
            "Successfully applied configuration to spindexer motor ID "
                + Hardware.SPINDEXER_MOTOR_ID);
        return;
      }
    }
    DriverStation.reportError(
        "CRITICAL: Failed to configure spindexer Talon ID "
            + Hardware.SPINDEXER_MOTOR_ID
            + " after "
            + MAX_APPLY_CONFIG_ATTEMPTS
            + " attempts: "
            + status.getDescription(),
        true);
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    Objects.requireNonNull(inputs, "inputs must not be null");
    StatusCode status =
        BaseStatusSignal.refreshAll(velocitySignal, statorCurrentSignal, supplyCurrentSignal);
    if (!status.isOK()) {
      // Refresh failed (e.g. CAN bus disconnect); keep last known-good values
      return;
    }
    inputs.velocityRPS = velocitySignal.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentSignal.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrentSignal.getValueAsDouble();
  }

  @Override
  public void setVelocity(double rps, double accelRotPerSecSq) {
    spindexerMotor.setControl(velocityRequest.withVelocity(rps).withAcceleration(accelRotPerSecSq));
  }

  @Override
  public void stop() {
    spindexerMotor.stopMotor();
  }

  @Override
  public double getSimMotorVoltage() {
    return spindexerMotor.getSimState().getMotorVoltage();
  }

  @Override
  public void setSimRotorVelocity(double rotorVelocityRPS) {
    spindexerMotor.getSimState().setRotorVelocity(rotorVelocityRPS);
  }
}
