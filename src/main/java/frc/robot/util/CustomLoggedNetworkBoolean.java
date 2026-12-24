package frc.robot.util;

import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedBoolean;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Manages a boolean value published to the root table of NT. */
public class CustomLoggedNetworkBoolean implements BooleanSupplier, LoggableInputs {
  private final String key;
  private final BooleanEntry entry;
  private boolean defaultValue = false;
  private TimestampedBoolean sample;

  /**
   * Creates a new CustomLoggedNetworkBoolean, for handling a boolean input sent via NetworkTables.
   *
   * @param key The key for the boolean, published to the root table of NT or
   *     "/NetworkInputs/{key}" when logged.
   */
  public CustomLoggedNetworkBoolean(String key) {
    this.key = key.startsWith("/") ? key.substring(1) : key;
    this.entry = NetworkTableInstance.getDefault().getBooleanTopic(key).getEntry(false);
    this.sample = new TimestampedBoolean(0, 0, defaultValue);
  }

  /**
   * Creates a new CustomLoggedNetworkBoolean, for handling a boolean input sent via NetworkTables.
   *
   * @param key The key for the boolean, published to the root table of NT or
   *     "/NetworkInputs/{key}" when logged.
   * @param defaultValue The default value if no value in NT is found.
   */
  public CustomLoggedNetworkBoolean(String key, boolean defaultValue) {
    this(key);
    setDefault(defaultValue);
    this.sample = new TimestampedBoolean(0, 0, defaultValue);
  }

  /**
   * Updates the default value, which is used if no value in NT is found.
   *
   * @param defaultValue The new default value.
   */
  public void setDefault(boolean defaultValue) {
    this.defaultValue = defaultValue;
    if (!Logger.hasReplaySource()) entry.set(entry.get(defaultValue));
  }

  /**
   * Publishes a new value. Note that the value will not be returned by {@link #get()} until the
   * next cycle.
   *
   * @param value The new value.
   */
  public void set(boolean value) {
    if (!Logger.hasReplaySource()) entry.set(value);
  }

  /**
   * Returns the current value.
   *
   * @return The current value.
   */
  public boolean get() {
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
    sample = new TimestampedBoolean(table.get(key + "/timestampNs", fallback), 0, value);
  }

  /** Sample once per owning subsystem loop before checking for changes. */
  public void periodic() {
    if (!Logger.hasReplaySource()) {
      sample = entry.getAtomic(defaultValue);
    }
    Logger.processInputs("NetworkInputs", this);
  }

  @Override
  public boolean getAsBoolean() {
    return sample.value;
  }

  public TimestampedBoolean getAtomic() {
    return sample;
  }

  public boolean hasChangedSince(long lastChangeTime) {
    return sample.timestamp > lastChangeTime;
  }
}
