package frc.robot.subsystems.arm;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
// AGREGADO: orden para que un motor siga a otro
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
// AGREGADO: indica si el seguidor gira igual o al reves
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
// AGREGADO: constantes del brazo
import frc.robot.Constants.ArmConstants;

/**
 * Brazo real con 2 Kraken X60 (TalonFX, Phoenix 6): un lider y un seguidor.
 * IMPORTANTE: el brazo debe estar tocando el piso (90 grados) al encender el robot.
 */
public class ArmIOCTRE implements ArmIO {

  // AGREGADO: motor lider, recibe todas las ordenes
  private final TalonFX motor = new TalonFX(ArmConstants.kLeaderId);
  // AGREGADO: motor seguidor, copia al lider
  private final TalonFX follower = new TalonFX(ArmConstants.kFollowerId);

  private final MotionMagicVoltage positionRequest = new MotionMagicVoltage(0);
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> position = motor.getPosition();
  private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
  private final StatusSignal<Voltage> volts = motor.getMotorVoltage();
  private final StatusSignal<Current> current = motor.getStatorCurrent();
  private final StatusSignal<Temperature> temp = motor.getDeviceTemp();

  // AGREGADO: corriente del seguidor, para vigilarlo
  private final StatusSignal<Current> followerCurrent = follower.getStatorCurrent();
  // AGREGADO: temperatura del seguidor
  private final StatusSignal<Temperature> followerTemp = follower.getDeviceTemp();

  public ArmIOCTRE() {
    TalonFXConfiguration config = new TalonFXConfiguration();

    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // Voltaje positivo debe SUBIR el brazo. Si baja, cambiar a Clockwise_Positive.
    // AGREGADO: el sentido de giro se elige en Constants
    config.MotorOutput.Inverted =
        ArmConstants.kLeaderClockwisePositive
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

    config.Feedback.SensorToMechanismRatio = GEAR_RATIO;

    // PID y feedforward (valores iniciales, hay que ajustarlos)
    config.Slot0.GravityType = GravityTypeValue.Arm_Cosine; // posicion 0 = horizontal
    config.Slot0.kG = ArmConstants.kG; // AGREGADO: valor en Constants
    config.Slot0.kS = ArmConstants.kS; // AGREGADO: valor en Constants
    config.Slot0.kV = ArmConstants.kV; // AGREGADO: valor en Constants
    config.Slot0.kP = ArmConstants.kP; // AGREGADO: valor en Constants
    config.Slot0.kD = ArmConstants.kD; // AGREGADO: valor en Constants

    config.MotionMagic.MotionMagicCruiseVelocity = MAX_VEL_DEG_PER_SEC / 360.0;
    config.MotionMagic.MotionMagicAcceleration = MAX_ACCEL_DEG_PER_SEC2 / 360.0;

    // Limites por software
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = toRotations(MAX_ANGLE_DEG);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = toRotations(MIN_ANGLE_DEG);

    config.CurrentLimits.StatorCurrentLimit = ArmConstants.kStatorCurrentLimitAmps; // AGREGADO
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = ArmConstants.kSupplyCurrentLimitAmps; // AGREGADO
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    motor.getConfigurator().apply(config);
    // AGREGADO: el seguidor usa la misma configuracion (freno y limites de corriente)
    follower.getConfigurator().apply(config);
    motor.setPosition(toRotations(MIN_ANGLE_DEG));

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, current, temp, followerCurrent, followerTemp); // AGREGADO: seguidor
    // AGREGADO: el seguidor copia el voltaje del lider, por eso se envia mas rapido
    volts.setUpdateFrequency(100.0);

    // AGREGADO: pone al segundo Kraken a seguir al lider
    follower.setControl(
        new Follower(
            ArmConstants.kLeaderId,
            ArmConstants.kFollowerOpposed
                ? MotorAlignmentValue.Opposed
                : MotorAlignmentValue.Aligned));
  }

  /** Angulo del robot (90-180) a rotaciones del mecanismo (0 = horizontal). */
  private static double toRotations(double angleDeg) {
    return (angleDeg - MIN_ANGLE_DEG) / 360.0;
  }

  @Override
  public void updateInputs(ArmIOInputs inputs) {
    // AGREGADO: "connected" tambien revisa las senales del seguidor
    inputs.connected =
        BaseStatusSignal.refreshAll(
                position, velocity, volts, current, temp, followerCurrent, followerTemp)
            .isOK();
    inputs.positionDeg = position.getValueAsDouble() * 360.0 + MIN_ANGLE_DEG;
    inputs.velocityDegPerSec = velocity.getValueAsDouble() * 360.0;
    inputs.appliedVolts = volts.getValueAsDouble();
    // AGREGADO: suma la corriente de los 2 motores
    inputs.currentAmps = current.getValueAsDouble() + followerCurrent.getValueAsDouble();
    // AGREGADO: muestra el motor mas caliente
    inputs.tempCelsius = Math.max(temp.getValueAsDouble(), followerTemp.getValueAsDouble());
  }

  @Override
  public void setTargetAngle(double angleDeg) {
    double clamped = MathUtil.clamp(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    motor.setControl(positionRequest.withPosition(toRotations(clamped)));
  }

  @Override
  public void setVoltage(double v) {
    motor.setControl(voltageRequest.withOutput(MathUtil.clamp(v, -12.0, 12.0)));
  }

  @Override
  public void stop() {
    motor.setControl(neutralRequest);
  }
}