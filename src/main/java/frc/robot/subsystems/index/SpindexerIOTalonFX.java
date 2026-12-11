package frc.robot.subsystems.index;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Frequency;
import edu.wpi.first.units.measure.Temperature;
import java.util.Objects;

public class SpindexerIOTalonFX implements SpindexerIO {
  private TalonFX spindexerMotor;
  private final StatusSignal<AngularVelocity> spindexerRPS;
  private final StatusSignal<Current> statorCurrentAmps;
  private final StatusSignal<Current> supplyCurrentAmps;
  private final StatusSignal<Temperature> motorTemp;

  private final VelocityTorqueCurrentFOC velocityRequest = new VelocityTorqueCurrentFOC(0.0);

  private final BaseStatusSignal[] signals;

  public SpindexerIOTalonFX(TalonFX spindexerMotor) {
    this.spindexerMotor = Objects.requireNonNull(spindexerMotor, "motor must not be null");
    spindexerRPS = spindexerMotor.getVelocity();
    statorCurrentAmps = spindexerMotor.getStatorCurrent();
    supplyCurrentAmps = spindexerMotor.getSupplyCurrent();
    motorTemp = spindexerMotor.getDeviceTemp();

    signals =
        new BaseStatusSignal[] {spindexerRPS, statorCurrentAmps, supplyCurrentAmps, motorTemp};
    BaseStatusSignal.setUpdateFrequencyForAll(
        Frequency.ofBaseUnits(40, Hertz), spindexerRPS, statorCurrentAmps, supplyCurrentAmps);
    BaseStatusSignal.setUpdateFrequencyForAll(Frequency.ofBaseUnits(4, Hertz), motorTemp);
    spindexerMotor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(SpindexerIOInputs inputs) {
    StatusSignal.refreshAll(signals);
    inputs.velocityRPS = spindexerRPS.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrentAmps.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrentAmps.getValueAsDouble();
    inputs.motorTempCelsius = motorTemp.getValueAsDouble();
    inputs.isConnected = BaseStatusSignal.isAllGood(signals);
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
