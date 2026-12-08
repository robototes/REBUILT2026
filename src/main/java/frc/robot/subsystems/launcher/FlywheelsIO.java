package frc.robot.subsystems.launcher;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelsIO {
  @AutoLog
  public static class FlywheelIOInputs {

    double flywheelOneRPS;
    double flywheelOneStatorCurrent;
    double flywheelOneSupplyCurrent;
    double flywheelTwoRPS;
    double flywheelTwoStatorCurrent;
    double flywheelTwoSupplyCurrent;
    boolean isConnected;
  }

  public default void updateInputs(FlywheelIOInputs inputs) {}
}
