package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;

public class ArmSubsystem extends SubsystemBase {

  private static final double TOLERANCE_DEG = 2.0;
  private static final double MANUAL_MAX_VOLTS = 4.0;

  private final ArmIO io;
  private final ArmIO.ArmIOInputs inputs = new ArmIO.ArmIOInputs();
  private double targetDeg = ArmIO.MIN_ANGLE_DEG;

  // Dibujo del brazo para ver en el simulador
  private final Mechanism2d mechanism = new Mechanism2d(2.0, 2.0);
  private final MechanismLigament2d ligament =
      mechanism.getRoot("Pivote", 1.0, 0.2).append(new MechanismLigament2d("Brazo", 0.5, 0.0));

  /** Usa el motor real en el robot y la simulacion en la computadora. */
  public ArmSubsystem() {
    this(RobotBase.isReal() ? new ArmIOCTRE() : new ArmIOSim());
  }

  public ArmSubsystem(ArmIO io) {
    this.io = io;
    SmartDashboard.putData("Arm/Mechanism", mechanism);
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);

    if (DriverStation.isDisabled()) {
      io.stop();
      targetDeg = inputs.positionDeg;
    }

    ligament.setAngle(inputs.positionDeg - ArmIO.MIN_ANGLE_DEG);

    SmartDashboard.putBoolean("Arm/Connected", inputs.connected);
    SmartDashboard.putNumber("Arm/AngleDeg", inputs.positionDeg);
    SmartDashboard.putNumber("Arm/TargetDeg", targetDeg);
    SmartDashboard.putNumber("Arm/Volts", inputs.appliedVolts);
    SmartDashboard.putNumber("Arm/Amps", inputs.currentAmps);
    SmartDashboard.putNumber("Arm/TempC", inputs.tempCelsius);
  }

  public double getAngle() {
    return inputs.positionDeg;
  }

  public boolean atTarget() {
    return Math.abs(inputs.positionDeg - targetDeg) <= TOLERANCE_DEG;
  }

  private void setTarget(double angleDeg) {
    targetDeg = MathUtil.clamp(angleDeg, ArmIO.MIN_ANGLE_DEG, ArmIO.MAX_ANGLE_DEG);
    io.setTargetAngle(targetDeg);
  }

  // ===== Comandos =====

  /** Va a un angulo y termina al llegar. El motor sigue sosteniendo la posicion. */
  public Command goToAngle(double angleDeg) {
    return run(() -> setTarget(angleDeg)).until(this::atTarget);
  }

  public Command goToFloor() {
    return goToAngle(ArmIO.MIN_ANGLE_DEG);
  }

  public Command goUp() {
    return goToAngle(ArmIO.MAX_ANGLE_DEG);
  }

  /** Control con joystick (-1 a 1). Al soltar el comando, sostiene la posicion. */
  public Command manual(DoubleSupplier axis) {
    return runEnd(
        () -> {
          double volts =
              MathUtil.applyDeadband(axis.getAsDouble(), 0.1) * MANUAL_MAX_VOLTS;
          boolean atTop = inputs.positionDeg >= ArmIO.MAX_ANGLE_DEG && volts > 0;
          boolean atBottom = inputs.positionDeg <= ArmIO.MIN_ANGLE_DEG && volts < 0;
          io.setVoltage(atTop || atBottom ? 0.0 : volts);
          targetDeg = inputs.positionDeg;
        },
        () -> setTarget(inputs.positionDeg));
  }
}