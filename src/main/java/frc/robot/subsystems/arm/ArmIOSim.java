package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
// AGREGADO: constantes del brazo
import frc.robot.Constants.ArmConstants;

/** Brazo simulado. Internamente: 0 rad = horizontal (90 grados del robot). */
public class ArmIOSim implements ArmIO {

  private static final double LENGTH_METERS = 0.5; // CAMBIAR
  private static final double MASS_KG = 3.0; // CAMBIAR
  private static final double DT = 0.02;

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          DCMotor.getKrakenX60(ArmConstants.kMotorCount), // AGREGADO: 2 Kraken X60
          GEAR_RATIO,
          SingleJointedArmSim.estimateMOI(LENGTH_METERS, MASS_KG),
          LENGTH_METERS,
          toRadians(MIN_ANGLE_DEG),
          toRadians(MAX_ANGLE_DEG),
          true, // simular gravedad
          toRadians(MIN_ANGLE_DEG));

  private final ProfiledPIDController pid =
      new ProfiledPIDController(
          30.0,
          0.0,
          0.5,
          new TrapezoidProfile.Constraints(
              Units.degreesToRadians(MAX_VEL_DEG_PER_SEC),
              Units.degreesToRadians(MAX_ACCEL_DEG_PER_SEC2)));

  // kS, kG, kV
  private final ArmFeedforward feedforward = new ArmFeedforward(0.0, 0.065, 1.9); // AGREGADO: kG a la mitad por tener 2 motores

  private boolean closedLoop = false;
  private double goalRad = 0.0;
  private double manualVolts = 0.0;
  private double appliedVolts = 0.0;

  private static double toRadians(double angleDeg) {
    return Units.degreesToRadians(angleDeg - MIN_ANGLE_DEG);
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    if (closedLoop) {
      double pidVolts = pid.calculate(sim.getAngleRads(), goalRad);
      TrapezoidProfile.State setpoint = pid.getSetpoint();
      appliedVolts =
          pidVolts + feedforward.calculate(setpoint.position, setpoint.velocity);
    } else {
      appliedVolts = manualVolts;
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);

    sim.setInputVoltage(appliedVolts);
    sim.update(DT);

    inputs.connected = true;
    inputs.positionDeg = Units.radiansToDegrees(sim.getAngleRads()) + MIN_ANGLE_DEG;
    inputs.velocityDegPerSec = Units.radiansToDegrees(sim.getVelocityRadPerSec());
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.tempCelsius = 25.0;
  }

  @Override
  public void setTargetAngle(double angleDeg) {
    if (!closedLoop) {
      pid.reset(sim.getAngleRads(), sim.getVelocityRadPerSec());
      closedLoop = true;
    }
    goalRad = toRadians(MathUtil.clamp(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG));
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    manualVolts = volts;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }
}