package frc.robot.subsystems.flywheel_IOs;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Temperature;

public class FlywheelOneIOTalonFX implements FlywheelOneIO {
  private TalonFX flywheelOne;

  // Status Signals
  private final StatusSignal<AngularVelocity> velocityRPS;
  private final StatusSignal<Current> statorCurrentAmps;
  private final StatusSignal<Current> supplyCurrentAmps;
  private final StatusSignal<Temperature> motorTemp;

  private final BaseStatusSignal[] signals;
  private final Debouncer connectedDebouncer = new Debouncer(0.5, DebounceType.kFalling);

  public FlywheelOneIOTalonFX(TalonFX flywheel1) {
    this.flywheelOne = flywheel1;
    this.velocityRPS = flywheelOne.getVelocity();
    this.statorCurrentAmps = flywheelOne.getStatorCurrent();
    this.supplyCurrentAmps = flywheelOne.getSupplyCurrent();
    this.motorTemp = flywheelOne.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(Frequency.ofBaseUnits(40, Hertz),
        velocityRPS, statorCurrentAmps, supplyCurrentAmps);
    BaseStatusSignal.setUpdateFrequencyForAll(Frequency.ofBaseUnits(4, Hertz), motorTemp);
    flywheelOne.optimizeBusUtilization();
    signals = new BaseStatusSignal[] {velocityRPS, statorCurrentAmps, supplyCurrentAmps, motorTemp};
  }

  @Override
  public void updateInputs(FlywheelOneIOInputs inputs) {
    StatusCode status = BaseStatusSignal.refreshAll(signals);
    inputs.velocityRPS = velocityRPS.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
    inputs.motorTemp = motorTemp.getValueAsDouble();
    inputs.isConnected = connectedDebouncer.calculate(status.isOK());
  }
}
