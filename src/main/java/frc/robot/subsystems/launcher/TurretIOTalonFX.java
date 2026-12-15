package frc.robot.subsystems.launcher;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.AnalogInput;
import frc.robot.generated.CompTunerConstants;
import frc.robot.util.StatusSignalRefresher;

import java.util.Objects;

public class TurretIOTalonFX implements TurretIO {

  private final TalonFX turretMotor;
  private final AnalogInput limitSwitch;
  private final PositionVoltage positionRequest = new PositionVoltage(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final StatusSignal<Angle> positionRotations;
  private final StatusSignal<AngularVelocity> velocityRPS;
  private final StatusSignal<Current> statorCurrentAmps;
  private final StatusSignal<Temperature> motorTemp;

  private final Debouncer connectedDebouncer = new Debouncer(0.5, DebounceType.kFalling);

  private final BaseStatusSignal[] signals;

  public TurretIOTalonFX(TalonFX motor, AnalogInput lSwitch) {
    this.turretMotor = Objects.requireNonNull(motor, "Turret motor cannot be null");
    this.limitSwitch = Objects.requireNonNull(lSwitch, "Turret limit switch cannot be null");
    this.positionRotations = turretMotor.getPosition();
    this.velocityRPS = turretMotor.getVelocity();
    this.statorCurrentAmps = turretMotor.getStatorCurrent();
    this.motorTemp = turretMotor.getDeviceTemp();
    StatusSignalRefresher.getInstance().addStatusSignals(CompTunerConstants.kCANBus.getName(), positionRotations, velocityRPS, statorCurrentAmps);
    BaseStatusSignal.setUpdateFrequencyForAll(4, motorTemp);
    turretMotor.optimizeBusUtilization();
    signals = new BaseStatusSignal[] {positionRotations, velocityRPS, statorCurrentAmps, motorTemp};
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    BaseStatusSignal.refreshAll(signals);
    inputs.positionRotations = positionRotations.getValueAsDouble();
    inputs.velocityRPS = velocityRPS.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
    inputs.limitSwitchVolts = limitSwitch.getVoltage();
    inputs.motorTemp = motorTemp.getValueAsDouble();
    inputs.isConnected = BaseStatusSignal.isAllGood(positionRotations, velocityRPS, statorCurrentAmps);
  }

  @Override
  public void setPosition(double rotations, double feedforwardVolts) {
    turretMotor.setControl(
        positionRequest.withPosition(rotations).withFeedForward(feedforwardVolts));
  }

  @Override
  public void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {
    turretMotor.setControl(
        voltageRequest.withOutput(voltage).withIgnoreSoftwareLimits(ignoreSoftLimits));
  }

  @Override
  public void stop() {
    turretMotor.stopMotor();
  }

  @Override
  public void setNeutralMode(NeutralModeValue mode) {
    turretMotor.setNeutralMode(mode);
  }

  @Override
  public void zeroPosition() {
    turretMotor.setPosition(0);
  }
}
