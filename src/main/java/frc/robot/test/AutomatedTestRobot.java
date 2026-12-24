package frc.robot.test;

import frc.robot.Robot;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.Timer;

/** Exercises actual autonomous and disabled callbacks in desktop simulation. */
public class AutomatedTestRobot extends Robot {
  private final Timer timer = new Timer();
  private boolean requestedAuto;
  private boolean sawAuto;
  private boolean requestedDisable;
  private boolean sawDisable;

  @Override
  public void startCompetition() {
    try {
      if (!isSimulation()) throw new IllegalStateException("AutomatedTestRobot requires simulation");
      super.startCompetition();
      if (!sawAuto || !sawDisable) throw new IllegalStateException("Incomplete simulation run");
    } catch (Throwable throwable) {
      DriverStationErrors.reportError(
          "Automated simulation failed: " + throwable, throwable.getStackTrace());
      System.exit(1);
    }
  }

  @Override
  public void simulationStart() {
    super.simulationStart();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    timer.restart();
  }

  @Override
  public void autonomousPeriodic() {
    super.autonomousPeriodic();
    if (requestedAuto && !requestedDisable) sawAuto = true;
  }

  @Override
  public void disabledPeriodic() {
    super.disabledPeriodic();
    if (requestedDisable) sawDisable = true;
  }

  @Override
  public void simulationPeriodic() {
    super.simulationPeriodic();
    if (!requestedAuto && timer.hasElapsed(2.0)) {
      DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
      DriverStationSim.setEnabled(true);
      requestedAuto = true;
      timer.restart();
    } else if (requestedAuto && !requestedDisable && timer.hasElapsed(10.0)) {
      DriverStationSim.setEnabled(false);
      requestedDisable = true;
      timer.restart();
    } else if (requestedDisable && timer.hasElapsed(2.0)) {
      if (!sawAuto || !sawDisable) throw new IllegalStateException("Missing robot mode transition");
      suppressExitWarning(true);
      endCompetition();
      return;
    }
    DriverStationSim.notifyNewData();
  }
}
