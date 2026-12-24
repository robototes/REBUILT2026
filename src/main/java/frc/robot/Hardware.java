package frc.robot;

import org.wpilib.hardware.bus.CANPort;

public class Hardware {
  // Intake Motors (15-19)
  public static final int INTAKE_PIVOT_MOTOR_ID = 15;
  public static final int INTAKE_MOTOR_ONE_ID = 16;
  public static final int INTAKE_MOTOR_TWO_ID = 17;
  public static final int BLOCKER_MOTOR_ID = 18;

  // Launcher Motors (20-29)
  public static final int FLYWHEEL_ONE_ID = 20;
  public static final int FLYWHEEL_TWO_ID = 21;
  public static final int HOOD_MOTOR_ID = 22;
  public static final int TURRET_MOTOR_ID = 23;
  public static final int HALL_EFFECT_SENSOR_ID = 0; // Analog input

  // Indexing Motors (30-34)
  public static final int FEEDER_MOTOR_ID = 30;
  public static final int SPINDEXER_MOTOR_ID = 31;

  // Climb Motor (35-39)
  public static final int CLIMB_MOTOR_ID = 35;

  // CANdle
  public static final int CANDLE_ID = 40;

  // Assume the PDH is wired to the default Phoenix Systemcore bus. Verify on the robot.
  public static final CANPort PDH_PORT = CANPort.CAN_S2;
  public static final int PDH_ID = 1;
  // Swerve: 1-12
  // Check CompTunerConstants

  // Vision
  // TODO: Use more descriptive names for Limelights once their positions are known.
  public static final String LIMELIGHT_A = "limelight-a";
  public static final String LIMELIGHT_B = "limelight-b";
  public static final String LIMELIGHT_C = "limelight-c";
}
