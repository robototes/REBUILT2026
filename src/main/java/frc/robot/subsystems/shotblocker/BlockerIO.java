package frc.robot.subsystems.shotblocker;

import org.littletonrobotics.junction.AutoLog;

public interface BlockerIO {
  @AutoLog
  public static class BlockerIOInputs {
    public double blockerPosition;
    public double statorCurrent;
    public double supplyCurrent;
    public double motorTemp;
    public boolean isConnected;
  }

  public default void updateInputs(BlockerIOInputs inputs) {}
}
