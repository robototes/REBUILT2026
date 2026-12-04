package frc.robot.subsystems.index;

public interface SpindexerIO {

  public static class SpindexerIOInputs {
    public double velocityRPS = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
  }

  public void updateInputs(SpindexerIOInputs inputs);

  public default void setVelocity(double rps, double accelRotPerSecSq) {}

  public default void stop() {}

  // Simulation hooks (no-ops unless the implementation drives a simulated motor)
  public default double getSimMotorVoltage() {
    return 0.0;
  }

  public default void setSimRotorVelocity(double rotorVelocityRPS) {}
}
