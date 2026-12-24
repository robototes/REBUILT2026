package frc.robot.subsystems.auto;

import frc.robot.util.CustomSendableChooser;

/** An autonomous chooser whose available paths can be updated at runtime. */
public class DynamicSendableChooser<T> extends CustomSendableChooser<T> {
  public void clearOptions() {
    clear();
  }
}
