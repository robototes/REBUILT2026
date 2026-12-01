package frc.robot.subsystems.flywheel_IOs;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelTwoIO {
  @AutoLog
  public static class FlywheelTwoIOInputs {
    public double velocityRPS = 0;
    public double statorCurrentAmps = 0;
    public double supplyCurrentAmps = 0;
    public double motorTemp = 0;
    public boolean isConnected = false;
  }

  public default void updateInputs(FlywheelTwoIOInputs inputs) {}
}
