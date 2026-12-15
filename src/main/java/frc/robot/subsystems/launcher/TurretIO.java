package frc.robot.subsystems.launcher;

import org.littletonrobotics.junction.AutoLog;

import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Voltage;

public interface TurretIO {

  @AutoLog
  public static class TurretIOInputs {
    public double positionRotations;
    public double velocityRPS;
    public double statorCurrentAmps;
    public double limitSwitchVolts;
    public double motorTemp;
    public boolean isConnected;
  }

  public default void updateInputs(TurretIOInputs inputs) {}
  
  public default void setPosition(double rotations, double feedforwardVolts) {}

  public default void setVoltage(Voltage voltage, boolean ignoreSoftLimits) {}

  public default void stop() {}

  public default void setNeutralMode(NeutralModeValue mode) {}

  public default void zeroPosition() {}
}
