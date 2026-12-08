package frc.robot.subsystems.shotblocker;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import java.util.Objects;

public class BlockerIOTalonFX implements BlockerIO {
  private final TalonFX blockerMotor;

  private final StatusSignal<Angle> blockerPosition;
  private final StatusSignal<Current> statorCurrent;
  private final StatusSignal<Current> supplyCurrent;
  private final StatusSignal<Temperature> motorTemp;

  private final Debouncer connectionDebouncer = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  private final BaseStatusSignal[] signals;

  public BlockerIOTalonFX(TalonFX blockerMotor) {
    this.blockerMotor = Objects.requireNonNull(blockerMotor, "Blocker motor cannot be null");
    this.statorCurrent = blockerMotor.getStatorCurrent();
    this.supplyCurrent = blockerMotor.getSupplyCurrent();
    this.blockerPosition = blockerMotor.getPosition();
    this.motorTemp = blockerMotor.getDeviceTemp();
    BaseStatusSignal.setUpdateFrequencyForAll(40, statorCurrent, supplyCurrent, blockerPosition);
    BaseStatusSignal.setUpdateFrequencyForAll(4, motorTemp);
    blockerMotor.optimizeBusUtilization();

    this.signals =
        new BaseStatusSignal[] {statorCurrent, supplyCurrent, blockerPosition, motorTemp};
  }

  @Override
  public void updateInputs(BlockerIOInputs inputs) {
    StatusCode status = BaseStatusSignal.refreshAll(signals);
    inputs.blockerPosition = blockerPosition.getValueAsDouble();
    inputs.statorCurrent = statorCurrent.getValueAsDouble();
    inputs.supplyCurrent = supplyCurrent.getValueAsDouble();
    inputs.motorTemp = motorTemp.getValueAsDouble();
    inputs.isConnected = connectionDebouncer.calculate(status.isOK());
  }
}
