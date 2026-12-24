package frc.robot.util;

import org.wpilib.networktables.DoubleEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDouble;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Manages a number value published to the root table of NT. */
public class CustomLoggedNetworkNumber implements DoubleSupplier, LoggableInputs {
  private final String key;
  private final DoubleEntry entry;
  private double defaultValue = 0.0;
  private TimestampedDouble sample;

  /**
   * Creates a new CustomLoggedNetworkNumber, for handling a number input sent via NetworkTables.
   *
   * @param key The key for the number, published to the root table of NT or
   *     "/NetworkInputs/{key}" when logged.
   */
  public CustomLoggedNetworkNumber(String key) {
    this.key = key.startsWith("/") ? key.substring(1) : key;
    this.entry = NetworkTableInstance.getDefault().getDoubleTopic(key).getEntry(0.0);
    this.sample = new TimestampedDouble(0, 0, defaultValue);
  }

  /**
   * Creates a new CustomLoggedNetworkNumber, for handling a number input sent via NetworkTables.
   *
   * @param key The key for the number, published to the root table of NT or
   *     "/NetworkInputs/{key}" when logged.
   * @param defaultValue The default value if no value in NT is found.
   */
  public CustomLoggedNetworkNumber(String key, double defaultValue) {
    this(key);
    setDefault(defaultValue);
    this.sample = new TimestampedDouble(0, 0, defaultValue);
  }

  /**
   * Updates the default value, which is used if no value in NT is found.
   *
   * @param defaultValue The new default value.
   */
  public void setDefault(double defaultValue) {
    this.defaultValue = defaultValue;
    if (!Logger.hasReplaySource()) entry.set(entry.get(defaultValue));
  }

  /**
   * Publishes a new value. Note that the value will not be returned by {@link #get()} until the
   * next cycle.
   *
   * @param value The new value.
   */
  public void set(double value) {
    if (!Logger.hasReplaySource()) entry.set(value);
  }

  /**
   * Returns the current value.
   *
   * @return The current value.
   */
  public double get() {
    return sample.value;
  }

  @Override
  public void toLog(LogTable table) {
    table.put(key, sample.value);
    table.put(key + "/timestampNs", sample.timestamp);
  }

  @Override
  public void fromLog(LogTable table) {
    if (table.get(key) == null) return;
    var value = table.get(key, defaultValue);
    // Legacy logs contain only the value. Generate one change per distinct sample.
    long fallback = sample.timestamp == 0 || value != sample.value
        ? table.getTimestampNanos() : sample.timestamp;
    sample = new TimestampedDouble(table.get(key + "/timestampNs", fallback), 0, value);
  }

  /** Sample once per owning subsystem loop before checking for changes. */
  public void periodic() {
    if (!Logger.hasReplaySource()) {
      sample = entry.getAtomic(defaultValue);
    }
    Logger.processInputs("NetworkInputs", this);
  }

  @Override
  public double getAsDouble() {
    return sample.value;
  }

  public TimestampedDouble getAtomic() {
    return sample;
  }

  public boolean hasChangedSince(long lastChangeTime) {
    return sample.timestamp > lastChangeTime;
  }
}
