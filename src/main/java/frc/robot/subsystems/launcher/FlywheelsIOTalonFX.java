package frc.robot.subsystems.launcher;

import static edu.wpi.first.units.Units.Hertz;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Frequency;

public class FlywheelsIOTalonFX implements FlywheelsIO {

  private StatusSignal<AngularVelocity> flywheelOneRPS;
  private StatusSignal<Current> flywheelOneStatorCurrent;
  private StatusSignal<Current> flywheelOneSupplyCurrent;
  private StatusSignal<AngularVelocity> flywheelTwoRPS;
  private StatusSignal<Current> flywheelTwoStatorCurrent;
  private StatusSignal<Current> flywheelTwoSupplyCurrent;

  private BaseStatusSignal[] signals;

  public FlywheelsIOTalonFX(TalonFX flywheelMotorOne, TalonFX flywheelMotorTwo) {
    flywheelMotorOne = flywheelMotorOne;
    flywheelMotorTwo = flywheelMotorTwo;
    flywheelOneRPS = flywheelMotorOne.getVelocity();
    flywheelTwoRPS = flywheelMotorTwo.getVelocity();
    flywheelOneStatorCurrent = flywheelMotorOne.getStatorCurrent();
    flywheelTwoStatorCurrent = flywheelMotorTwo.getStatorCurrent();
    flywheelOneSupplyCurrent = flywheelMotorOne.getSupplyCurrent();
    flywheelTwoSupplyCurrent = flywheelMotorTwo.getSupplyCurrent();

    signals =
        new BaseStatusSignal[] {
          flywheelOneRPS,
          flywheelTwoRPS,
          flywheelOneStatorCurrent,
          flywheelTwoStatorCurrent,
          flywheelOneSupplyCurrent,
          flywheelTwoSupplyCurrent
        };
    BaseStatusSignal.setUpdateFrequencyForAll(
        Frequency.ofBaseUnits(40, Hertz),
        flywheelOneRPS,
        flywheelTwoRPS,
        flywheelOneStatorCurrent,
        flywheelTwoStatorCurrent,
        flywheelOneSupplyCurrent,
        flywheelTwoSupplyCurrent);
    flywheelMotor.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    StatusSignal.refreshAll(signals);
    inputs.flywheelOneRPS = flywheelOneRPS.getValueAsDouble();
    inputs.flywheelTwoRPS = flywheelTwoRPS.getValueAsDouble();
    inputs.flywheelOneStatorCurrent = flywheelOneStatorCurrent.getValueAsDouble();
    inputs.flywheelTwoStatorCurrent = flywheelTwoStatorCurrent.getValueAsDouble();
    inputs.flywheelOneSupplyCurrent = flywheelOneSupplyCurrent.getValueAsDouble();
    inputs.flywheelOneSupplyCurrent = flywheelTwoSupplyCurrent.getValueAsDouble();
    inputs.isConnected = BaseStatusSignal.isAllGood(signals);
  }
}
