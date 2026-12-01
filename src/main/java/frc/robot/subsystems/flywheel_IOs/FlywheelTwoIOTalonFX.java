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

public class FlywheelTwoIOTalonFX implements FlywheelTwoIO {
  private TalonFX flywheelTwo;

  // Status Signals
  private final StatusSignal<AngularVelocity> velocityRPS;
  private final StatusSignal<Current> statorCurrentAmps;
  private final StatusSignal<Current> supplyCurrentAmps;
  private final StatusSignal<Temperature> motorTemp;

  private final BaseStatusSignal[] signals;
  private final Debouncer connectedDebouncer = new Debouncer(0.5, DebounceType.kFalling);

  public FlywheelTwoIOTalonFX(TalonFX flywheel2) {
    flywheelTwo = flywheel2;
    this.velocityRPS = flywheelTwo.getVelocity();
    this.statorCurrentAmps = flywheelTwo.getStatorCurrent();
    this.supplyCurrentAmps = flywheelTwo.getSupplyCurrent();
    this.motorTemp = flywheelTwo.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(Frequency.ofBaseUnits(40, Hertz), velocityRPS, statorCurrentAmps, supplyCurrentAmps);
    BaseStatusSignal.setUpdateFrequencyForAll(Frequency.ofBaseUnits(4, Hertz), motorTemp);
    flywheelTwo.optimizeBusUtilization();
    signals = new BaseStatusSignal[] {velocityRPS, statorCurrentAmps, supplyCurrentAmps, motorTemp};
  }

  @Override
  public void updateInputs(FlywheelTwoIOInputs inputs) {
    StatusCode status = BaseStatusSignal.refreshAll(signals);
    inputs.velocityRPS = velocityRPS.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
    inputs.motorTemp = motorTemp.getValueAsDouble();
    inputs.isConnected = connectedDebouncer.calculate(status.isOK());
  }
}
