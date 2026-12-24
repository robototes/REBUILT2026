package frc.robot.util;

import org.wpilib.networktables.BooleanEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedBoolean;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

/** Manages a boolean value published to the root table of NT. */
public class CustomLoggedNetworkBoolean implements BooleanSupplier {
  private final String key;
  private final BooleanEntry entry;
  private boolean defaultValue = false;
  private boolean value;

  /**
   * Creates a new CustomLoggedNetworkBoolean, for handling a boolean input sent via NetworkTables.
   *
   * @param key The key for the boolean, published to the root table of NT or
   *     "/DashboardInputs/{key}" when logged.
   */
  public CustomLoggedNetworkBoolean(String key) {
    this.key = key.startsWith("/") ? key.substring(1) : key;
    this.entry = NetworkTableInstance.getDefault().getBooleanTopic(key).getEntry(false);
    this.value = defaultValue;
    DashboardInputs.register(this::periodic);
  }

  /**
   * Creates a new CustomLoggedNetworkBoolean, for handling a boolean input sent via NetworkTables.
   *
   * @param key The key for the boolean, published to the root table of NT or
   *     "/DashboardInputs/{key}" when logged.
   * @param defaultValue The default value if no value in NT is found.
   */
  public CustomLoggedNetworkBoolean(String key, boolean defaultValue) {
    this(key);
    setDefault(defaultValue);
    this.value = defaultValue;
  }

  /**
   * Updates the default value, which is used if no value in NT is found.
   *
   * @param defaultValue The new default value.
   */
  public void setDefault(boolean defaultValue) {
    this.defaultValue = defaultValue;
    entry.set(entry.get(defaultValue));
  }

  /**
   * Publishes a new value. Note that the value will not be returned by {@link #get()} until the
   * next cycle.
   *
   * @param value The new value.
   */
  public void set(boolean value) {
    entry.set(value);
  }

  /**
   * Returns the current value.
   *
   * @return The current value.
   */
  public boolean get() {
    return value;
  }

  private final LoggableInputs inputs =
      new LoggableInputs() {
        public void toLog(LogTable table) {
          table.put(key, value);
        }

        public void fromLog(LogTable table) {
          value = table.get(key, defaultValue);
        }
      };

  public void periodic() {
    if (!Logger.hasReplaySource()) {
      value = entry.get(defaultValue);
    }
    Logger.processInputs("DashboardInputs", inputs);
  }

  @Override
  public boolean getAsBoolean() {
    return value;
  }

  public TimestampedBoolean getAtomic() {
    return entry.getAtomic();
  }

  public boolean hasChangedSince(long lastChangeTime) {
    return entry.getLastChange() > lastChangeTime;
  }
}
