// Description: Interfaz de la capa IO de la Garra (separa la logica del hardware).
// Authors: LamBot 3478
// Notes: Posicion en vueltas del motor, 0 = posicion inicial al prender, positivo = cerrar.
//        Voltaje positivo = cerrar.

package frc.robot.subsystems.intake;

public interface IntakeIO {

    // Voltaje al motor; positivo = cerrar
    void setVoltage(double volts);

    // Motor en neutro (brake), sin voltaje
    void stop();

    // Posicion del rotor (vueltas desde el cero)
    double getPositionRot();

    // Velocidad del rotor (vueltas/s)
    double getVelocityRps();

    // Corriente del motor (A): sube al apretar una pieza
    double getStatorCurrentAmps();

    // Voltaje que aplica el motor (V)
    double getAppliedVolts();

    // Temperatura del motor (grados C)
    double getTempCelsius();

    // False si la configuracion no se aplico o el motor no responde
    boolean isOk();

    // Pone la posicion actual del rotor en 0
    void zeroPosition();

    // True si este arranque del codigo puso el cero; false si conservo la posicion (deploy)
    boolean isZeroSetThisBoot();

    // Avanza la simulacion; el hardware real no hace nada
    default void updateSim(double dtSeconds) {}
}
