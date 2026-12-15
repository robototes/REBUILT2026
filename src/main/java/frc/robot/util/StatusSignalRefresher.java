package frc.robot.util;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import edu.wpi.first.wpilibj.DriverStation;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

public final class StatusSignalRefresher {
  private static final StatusSignalRefresher INSTANCE = new StatusSignalRefresher();

  public static StatusSignalRefresher getInstance() {
    return INSTANCE;
  }

  // Partitioned first by CAN bus network name, then by delayLoopCount
  private final Map<String, Map<Integer, List<BaseStatusSignal>>> pending = new TreeMap<>();

  private boolean finalized = false;
  private int cycle = 0;

  private static class RefreshGroup {
    final String canBus;
    final int divisor;
    final BaseStatusSignal[] signals;

    RefreshGroup(String canBus, int divisor, BaseStatusSignal[] signals) {
      this.canBus = canBus;
      this.divisor = divisor;
      this.signals = signals;
    }
  }

  private RefreshGroup[] refreshGroups = new RefreshGroup[0];

  /** Refreshed every loop on a specific CAN bus. */
  public void addStatusSignals(String canBus, BaseStatusSignal... signals) {
    addStatusSignals(canBus, 1, signals);
  }

  /** Refreshed every N loops on a specific CAN bus (temps, faults, etc). */
  public void addStatusSignals(String canBus, int delayLoopCount, BaseStatusSignal... signals) {
    if (finalized) {
      throw new IllegalStateException("Signals registered after finalize()");
    }
    pending
        .computeIfAbsent(canBus, k -> new TreeMap<>())
        .computeIfAbsent(delayLoopCount, k -> new ArrayList<>())
        .addAll(Arrays.asList(signals));
  }

  /** Call once, after every subsystem/IO is constructed. */
  public void finalizeStatusSignals() {
    List<RefreshGroup> groupsList = new ArrayList<>();

    for (Map.Entry<String, Map<Integer, List<BaseStatusSignal>>> busEntry : pending.entrySet()) {
      String canBus = busEntry.getKey();
      for (Map.Entry<Integer, List<BaseStatusSignal>> divisorEntry :
          busEntry.getValue().entrySet()) {
        int divisor = divisorEntry.getKey();
        BaseStatusSignal[] sigArray = divisorEntry.getValue().toArray(new BaseStatusSignal[0]);
        groupsList.add(new RefreshGroup(canBus, divisor, sigArray));
      }
    }

    refreshGroups = groupsList.toArray(new RefreshGroup[0]);
    finalized = true;
  }

  /** Call at the top of robotPeriodic(). */
  public void refreshStatusSignals() {
    for (RefreshGroup group : refreshGroups) {
      if (cycle % group.divisor == 0) {
        StatusCode status = BaseStatusSignal.refreshAll(group.signals);
        if (!status.isOK()) {
          DriverStation.reportWarning(
              "Failed to refresh status signals on CAN bus ["
                  + group.canBus
                  + "]: "
                  + status.getName(),
              false);
        }
      }
    }
    cycle++;
  }
}
