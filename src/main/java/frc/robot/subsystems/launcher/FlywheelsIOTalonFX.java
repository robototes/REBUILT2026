package frc.robot.subsystems.launcher;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Frequency;
import frc.robot.util.StatusSignalRefresher;

public class FlywheelsIOTalonFX implements FlywheelsIO {

  private StatusSignal<AngularVelocity> flywheelOneRPS;
  private StatusSignal<Current> flywheelOneStatorCurrent;
  private StatusSignal<Current> flywheelOneSupplyCurrent;
  private StatusSignal<AngularVelocity> flywheelTwoRPS;
  private StatusSignal<Current> flywheelTwoStatorCurrent;
  private StatusSignal<Current> flywheelTwoSupplyCurrent;

  private BaseStatusSignal[] signals;



  public FlywheelsIOTalonFX(TalonFX flywheelOne, TalonFX flywheelTwo) {
    flywheelOneRPS = flywheelOne.getVelocity();
    flywheelTwoRPS = flywheelTwo.getVelocity();
    flywheelOneStatorCurrent = flywheelOne.getStatorCurrent();
    flywheelTwoStatorCurrent = flywheelTwo.getStatorCurrent();
    flywheelOneSupplyCurrent = flywheelOne.getSupplyCurrent();
    flywheelTwoSupplyCurrent = flywheelTwo.getSupplyCurrent();
    StatusSignalRefresher.getInstance().addStatusSignals(CANBus.roboRIO().toString(), signals);

    signals =
        new BaseStatusSignal[] {
          flywheelOneRPS,
          flywheelTwoRPS,
          flywheelOneStatorCurrent,
          flywheelTwoStatorCurrent,
          flywheelOneSupplyCurrent,
          flywheelTwoSupplyCurrent
        };
    BaseStatusSignal.setUpdateFrequencyForAll(50, signals);
    flywheelOne.optimizeBusUtilization();
    flywheelTwo.optimizeBusUtilization();

  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    inputs.flywheelOneRPS = flywheelOneRPS.getValueAsDouble();
    inputs.flywheelTwoRPS = flywheelTwoRPS.getValueAsDouble();
    inputs.flywheelOneStatorCurrent = flywheelOneStatorCurrent.getValueAsDouble();
    inputs.flywheelTwoStatorCurrent = flywheelTwoStatorCurrent.getValueAsDouble();
    inputs.flywheelOneSupplyCurrent = flywheelOneSupplyCurrent.getValueAsDouble();
    inputs.flywheelTwoSupplyCurrent = flywheelTwoSupplyCurrent.getValueAsDouble();
    inputs.isConnected = BaseStatusSignal.isAllGood(signals);
  }
}
