package frc.robot.subsystems.flywheel_IOs;

import org.littletonrobotics.junction.AutoLog;

public interface FlywheelOneIO {
  @AutoLog
  public static class FlywheelOneIOInputs {
    public double velocityRPS = 0;
    public double statorCurrentAmps = 0;
    public double supplyCurrentAmps = 0;
    public double motorTemp = 0;

    public boolean isConnected = false;
  }

  public default void updateInputs(FlywheelOneIOInputs inputs) {}
}
