package frc.robot.util;

import org.wpilib.tunable.Tunables;

/** AdvantageKit records and replays selections through the WPILib tunable backend. */
public class CustomLoggedDashboardChooser<V> extends CustomSendableChooser<V> {
  public CustomLoggedDashboardChooser(String key) {
    Tunables.publish("SmartDashboard/" + key, this);
  }

  public void clearOptions() {
    clear();
  }

  public void addDefaultOption(String name, V value) {
    setDefaultOption(name, value);
  }

  public V get() {
    return getSelected();
  }
}
