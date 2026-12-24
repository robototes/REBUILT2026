package frc.robot.util;

import java.util.function.Consumer;
import org.wpilib.tunable.ComplexTunable;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableTable;

/** Mutable chooser backed by WPILib's tunable selection widget. */
public class CustomSendableChooser<V> implements ComplexTunable {
  private final Selectable<V> choices = new Selectable<>();

  public void addOption(String name, V object) {
    choices.add(name, object);
  }

  public void setDefaultOption(String name, V object) {
    choices.addDefault(name, object);
  }

  public void removeOption(String name) {
    choices.remove(name);
  }

  public String getSelectedName() {
    return choices.getSelectedName();
  }

  public V getSelected() {
    return choices.getSelected();
  }

  public void onChange(Consumer<V> listener) {
    choices.onChange((name, value) -> listener.accept(value));
  }

  public void clear() {
    choices.clear();
  }

  @Override
  public void publishTunable(TunableTable table) {
    choices.publishTunable(table);
  }

  @Override
  public String getTunableType() {
    return choices.getTunableType();
  }
}
