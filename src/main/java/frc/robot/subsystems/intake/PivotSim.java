package frc.robot.subsystems.intake;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.framework.RobotBase;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.command2.SubsystemBase;
import frc.robot.util.simulation.RobotSim;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismRoot2d;

public class PivotSim extends SubsystemBase {
  private final SingleJointedArmSim intakeArmSim;
  private final TalonFXSimState intakeArmSimState;

  private final LoggedMechanismRoot2d root;
  private final LoggedMechanismLigament2d arm;
  private final LoggedMechanism2d mech;

  // physical specs
  private static final double PIVOT_GEAR_RATIO = 36.0;
  private static final double ARM_LENGTH_METERS = UnitConversions.inchesToMeters(11.598);
  private static final double ARM_START_POS = 45; // starting position

  public PivotSim(TalonFX pivotMotor) {
    if (!RobotBase.isSimulation()) {
      throw new IllegalStateException("This is not sim what are you doing");
    }
    mech = new LoggedMechanism2d(40, 40);

    // define the simulator
    intakeArmSim =
        new SingleJointedArmSim(
            DCMotor.getKrakenX44(1),
            PIVOT_GEAR_RATIO,
            SingleJointedArmSim.estimateMOI(ARM_LENGTH_METERS, 2),
            ARM_LENGTH_METERS, // length
            UnitConversions.degreesToRadians(-120), // minimum arm angle
            UnitConversions.degreesToRadians(120), // maximum arm angle
            false,
            UnitConversions.degreesToRadians(ARM_START_POS)); // starting arm angle

    // update sim state and some configs
    intakeArmSimState = pivotMotor.getSimState();
    intakeArmSimState.setMotorType(MotorType.KrakenX44);
    intakeArmSimState.Orientation = ChassisReference.Clockwise_Positive;

    root = mech.getRoot("Shoulder", 20, 20);
    arm = root.append(new LoggedMechanismLigament2d("arm", ARM_LENGTH_METERS, 0));

    Logger.recordOutput("Pivot", mech);
  }

  // update sim
  public void updateArm() {

    intakeArmSim.setInput(intakeArmSimState.getMotorVoltage());
    intakeArmSim.update(RobotSim.UPDATE_S);

    double angleRads = intakeArmSim.getAngleRads();
    double motorRotations = UnitConversions.radiansToRotations(angleRads) * PIVOT_GEAR_RATIO;

    intakeArmSimState.setRawRotorPosition(motorRotations);
    intakeArmSimState.setRotorVelocity(
        UnitConversions.radiansToRotations(intakeArmSim.getVelocity()) * PIVOT_GEAR_RATIO);

    // update sim
    arm.setAngle(UnitConversions.radiansToDegrees(angleRads) + ARM_START_POS);
    Logger.recordOutput("Pivot", mech);
  }
}
