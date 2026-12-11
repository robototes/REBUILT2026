package frc.robot.subsystems.index;

import org.littletonrobotics.junction.AutoLog;

public interface SpindexerIO {
  @AutoLog
  public static class SpindexerIOInputs {
    public double velocityRPS;
    public double statorCurrentAmps;
    public double supplyCurrentAmps;
    public double motorTempCelsius;
    public boolean isConnected;
  }

  public default void updateInputs(SpindexerIOInputs inputs) {}

  public default void setVelocity(double rps, double accelRotPerSecSq) {}

  public default void stop() {}

  // Simulation hooks (no-ops unless the implementation drives a simulated motor)
  public default double getSimMotorVoltage() {
    return 0.0;
  }

  public default void setSimRotorVelocity(double rotorVelocityRPS) {}
}
