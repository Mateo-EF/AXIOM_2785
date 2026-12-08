// Description: Interfaz de la capa IO del Brazo (separa la logica del hardware).
// Authors: LamBot 3478
// Notes: Angulos en grados, positivo = subir (hacia atras). Voltaje positivo = subir.

package frc.robot.subsystems.arm;

public interface ArmIO {

    // Voltaje al motor lider (el seguidor lo copia); positivo = subir
    void setVoltage(double volts);

    // Motores en neutro (brake), sin voltaje
    void stop();

    // Lectura cruda del encoder absoluto (grados, -180..180), sin offset
    double getEncoderAbsoluteDeg();

    // Velocidad del brazo segun el encoder (grados/s)
    double getEncoderVelocityDegPerSec();

    // False si el encoder no responde: sin angulo no se puede controlar el brazo
    boolean isEncoderOk();

    // Limite de abajo: el TOF ve el brazo (lectura valida y cerca)
    boolean isLowerLimitDetected();

    // Limite de atras (arriba): switch magnetico activo
    boolean isBackSwitchPressed();

    // Distancia que mide el TOF (mm). Solo vale si isTofRangeValid()
    double getTofRangeMm();

    // True si la ultima lectura del TOF es valida (sin objetivo cerca es invalida, no es falla)
    boolean isTofRangeValid();

    // False si el TOF no responde en el CAN
    boolean isTofConnected();

    // Corriente del motor lider (A): sube mucho si el brazo se atasca
    double getStatorCurrentAmps();

    // Corriente del motor seguidor (A): si pelea con el lider, las dos suben sin moverse
    double getFollowerStatorCurrentAmps();

    // Velocidad del rotor de cada motor (vueltas/s). Opuestos = signos contrarios
    double getLeaderVelocityRps();

    double getFollowerVelocityRps();

    // Voltaje que aplica cada motor (V)
    double getLeaderAppliedVolts();

    double getFollowerAppliedVolts();

    // Angulo segun el rotor del lider (rotor / reduccion * 360). Solo referencia
    double getMotorAngleDeg();

    // Avanza la simulacion; el hardware real no hace nada
    default void updateSim(double dtSeconds) {}
}
