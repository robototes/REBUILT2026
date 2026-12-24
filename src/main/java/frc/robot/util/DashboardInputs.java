package frc.robot.util;

import java.util.ArrayList;
import java.util.List;

/** Updates timestamped NetworkTables inputs once per robot loop, including replay. */
public final class DashboardInputs {
  private DashboardInputs() {}

  private static final List<Runnable> updates = new ArrayList<>();

  static void register(Runnable update) {
    updates.add(update);
  }

  public static void update() {
    updates.forEach(Runnable::run);
  }
}
