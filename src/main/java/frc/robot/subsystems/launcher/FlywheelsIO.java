package frc.robot.subsystems.launcher;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelsIO {
  @AutoLog
  public static class FlywheelIOInputs {

    public double flywheelOneRPS = 0.0;
    public double flywheelOneStatorCurrent = 0.0;
    public double flywheelOneSupplyCurrent = 0.0;
    public double flywheelTwoRPS = 0.0;
    public double flywheelTwoStatorCurrent = 0.0;
    public double flywheelTwoSupplyCurrent = 0.0;
    public boolean isConnected = false;
  }

  public default void updateInputs(FlywheelIOInputs inputs) {}
}
