package frc.robot.subsystems.arm;

// AGREGADO: importa las constantes del brazo
import frc.robot.Constants.ArmConstants;

/**
 * Interfaz del hardware del brazo.
 * Convencion de angulos: 90 = tocando el piso (horizontal), 180 = apuntando arriba.
 */
public interface ArmIO {

  // ===== Limites =====
  // AGREGADO: el valor ahora viene de Constants
  double MIN_ANGLE_DEG = ArmConstants.kMinAngleDeg;
  // AGREGADO: el valor ahora viene de Constants
  double MAX_ANGLE_DEG = ArmConstants.kMaxAngleDeg;

  // ===== Mecanica (cambiar en Constants) =====
  // AGREGADO: el valor ahora viene de Constants
  double GEAR_RATIO = ArmConstants.kGearRatio;

  // ===== Velocidad del movimiento =====
  // AGREGADO: el valor ahora viene de Constants
  double MAX_VEL_DEG_PER_SEC = ArmConstants.kMaxVelDegPerSec;
  // AGREGADO: el valor ahora viene de Constants
  double MAX_ACCEL_DEG_PER_SEC2 = ArmConstants.kMaxAccelDegPerSec2;

  /** Datos que se leen del brazo en cada ciclo. */
  class ArmIOInputs {
    public boolean connected = false;
    public double positionDeg = MIN_ANGLE_DEG;
    public double velocityDegPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  void updateInputs(ArmIOInputs inputs);

  /** Mueve el brazo a un angulo (control en lazo cerrado). */
  void setTargetAngle(double angleDeg);

  /** Control manual por voltaje. Positivo = subir. */
  void setVoltage(double volts);

  void stop();
}