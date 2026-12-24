package frc.robot.util;

import java.util.LinkedHashMap;
import java.util.Map;
import java.util.function.Consumer;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableConfig;
import org.wpilib.tunable.TunableOption;
import org.wpilib.tunable.TunableTable;

/** WPILib tunables with the String Chooser topics used by the team's Elastic layout. */
public class CustomSendableChooser<V> implements ComplexTunable {
  private static final TunableConfig READ_ONLY = TunableConfig.of(TunableOption.IMMUTABLE);
  private final Map<String, V> options = new LinkedHashMap<>();
  private final Tunable<String[]> names = Tunable.createConfig(new String[0], READ_ONLY);
  private final Tunable<String> defaultName = Tunable.createConfig("", READ_ONLY);
  private final Tunable<String> active = Tunable.createConfig("", READ_ONLY);
  private Consumer<V> listener;
  // Elastic writes "selected" directly, without the separate /tune and /value topics.
  private final Tunable<String> selected =
      Tunable.createConfig("", TunableConfig.of(TunableOption.onTune(this::selectionChanged)));

  public void addOption(String name, V object) {
    options.put(name, object);
    updateOptions();
  }

  public void setDefaultOption(String name, V object) {
    defaultName.set(name);
    addOption(name, object);
  }

  public void removeOption(String name) {
    options.remove(name);
    if (name.equals(defaultName.get())) defaultName.set("");
    if (name.equals(selected.get())) selected.set("");
    updateOptions();
  }

  public String getSelectedName() {
    if (options.containsKey(selected.get())) return selected.get();
    return options.containsKey(defaultName.get()) ? defaultName.get() : null;
  }

  public V getSelected() {
    return options.get(getSelectedName());
  }

  public void onChange(Consumer<V> listener) {
    this.listener = listener;
  }

  public void clear() {
    options.clear();
    selected.set("");
    defaultName.set("");
    updateOptions();
  }

  private void updateOptions() {
    names.set(options.keySet().toArray(String[]::new));
    updateActive();
  }

  private void updateActive() {
    String name = getSelectedName();
    active.set(name == null ? "" : name);
  }

  private void selectionChanged() {
    updateActive();
    if (listener != null) listener.accept(getSelected());
  }

  @Override
  public void publishTunable(TunableTable table) {
    table.publish("default", defaultName);
    table.publish("options", names);
    table.publish("selected", selected);
    table.publish("active", active);
  }

  @Override
  public String getTunableType() {
    return "String Chooser";
  }
}
