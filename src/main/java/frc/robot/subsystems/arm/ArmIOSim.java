// Description: IO falsa del Brazo para simulacion y tests.
// Authors: LamBot 3478
// Notes: Modelo simple sin inercia: velocidad = (volts - kG*cos) / kV. Es determinista, y el
//        lazo cerrado con las constantes del brazo lo lleva a cada nivel.

package frc.robot.subsystems.arm;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.ArmConstants;

public class ArmIOSim implements ArmIO {

    // Topes fisicos del modelo: el piso y un poco arriba del limite
    private static final double kHardStopMinDeg = ArmConstants.kMinAngleDeg;
    private static final double kHardStopMaxDeg =
            ArmConstants.kMaxAngleDeg + ArmConstants.kSimHardStopMarginDeg;
    // Rango que reporta el TOF simulado con y sin el brazo enfrente
    private static final double kTofDetectedMm = 30.0;
    private static final double kTofClearMm = 500.0;

    private double volts = 0.0;
    // Neutro con brake: el brazo no se mueve aunque la gravedad empuje
    private boolean neutral = true;
    private double angleDeg = 0.0;
    private double velocityDegPerSec = 0.0;
    private boolean jammed = false;
    private boolean encoderConnected = true;
    private boolean tofConnected = true;
    // Diferencia fija entre rotor y encoder, para probar la holgura
    private double motorBacklashDeg = 0.0;
    // null = el sensor sigue al angulo; true/false = forzado por el test
    private Boolean lowerLimitOverride = null;
    private Boolean backSwitchOverride = null;

    @Override
    public void setVoltage(double volts) {
        this.volts = volts;
        neutral = false;
    }

    @Override
    public void stop() {
        volts = 0.0;
        neutral = true;
    }

    // Integra el modelo. En neutro el brake sostiene el brazo: no cae. Con 0 V el TalonFX
    // tambien aplica su modo neutro (brake), asi que tampoco cae
    @Override
    public void updateSim(double dtSeconds) {
        if (jammed || neutral || volts == 0.0) {
            velocityDegPerSec = 0.0;
            return;
        }
        double gravityVolts = ArmConstants.kG
                * Math.cos(Math.toRadians(angleDeg + ArmConstants.kHorizontalOffsetDeg));
        velocityDegPerSec = (volts - gravityVolts) / ArmConstants.kV;
        double next = angleDeg + velocityDegPerSec * dtSeconds;
        angleDeg = MathUtil.clamp(next, kHardStopMinDeg, kHardStopMaxDeg);
        if (angleDeg != next) {
            velocityDegPerSec = 0.0;
        }
    }

    // Encoder crudo = angulo + offset, en -180..180 como el CANcoder
    @Override
    public double getEncoderAbsoluteDeg() {
        return MathUtil.inputModulus(angleDeg + ArmConstants.kEncoderOffsetDeg, -180.0, 180.0);
    }

    @Override
    public double getEncoderVelocityDegPerSec() {
        return velocityDegPerSec;
    }

    @Override
    public boolean isEncoderOk() {
        return encoderConnected;
    }

    // TOF desconectado no detecta nada, como el real
    @Override
    public boolean isLowerLimitDetected() {
        if (lowerLimitOverride != null) {
            return lowerLimitOverride;
        }
        return tofConnected && angleDeg <= ArmConstants.kSimTofDetectDeg;
    }

    @Override
    public boolean isBackSwitchPressed() {
        return backSwitchOverride != null
                ? backSwitchOverride
                : angleDeg >= ArmConstants.kMaxAngleDeg + ArmConstants.kSimBackSwitchMarginDeg;
    }

    @Override
    public double getTofRangeMm() {
        return isLowerLimitDetected() ? kTofDetectedMm : kTofClearMm;
    }

    @Override
    public boolean isTofRangeValid() {
        return tofConnected;
    }

    @Override
    public boolean isTofConnected() {
        return tofConnected;
    }

    // Atascado: el motor llega a su limite de corriente; libre: 0
    @Override
    public double getStatorCurrentAmps() {
        return jammed ? ArmConstants.kStatorCurrentLimitAmps : 0.0;
    }

    @Override
    public double getFollowerStatorCurrentAmps() {
        return getStatorCurrentAmps();
    }

    // Rotor = brazo * reduccion; el seguidor opuesto gira con signo contrario
    @Override
    public double getLeaderVelocityRps() {
        return velocityDegPerSec / 360.0 * ArmConstants.kMotorToArmReduction;
    }

    @Override
    public double getFollowerVelocityRps() {
        return followerSign() * getLeaderVelocityRps();
    }

    @Override
    public double getLeaderAppliedVolts() {
        return neutral ? 0.0 : volts;
    }

    @Override
    public double getFollowerAppliedVolts() {
        return followerSign() * getLeaderAppliedVolts();
    }

    private static double followerSign() {
        return ArmConstants.kFollowerOpposesLeader ? -1.0 : 1.0;
    }

    @Override
    public double getMotorAngleDeg() {
        return angleDeg + motorBacklashDeg;
    }

    // Ultimo voltaje recibido
    public double getVolts() {
        return volts;
    }

    // Angulo real del modelo (grados)
    public double getAngleDeg() {
        return angleDeg;
    }

    // Para tests: pone el brazo en un angulo
    public void setAngleDeg(double angleDeg) {
        this.angleDeg = angleDeg;
        velocityDegPerSec = 0.0;
    }

    // Para tests: atasco = no se mueve y la corriente sube
    public void setJammed(boolean jammed) {
        this.jammed = jammed;
    }

    // Para tests: simula el encoder desconectado
    public void setEncoderConnected(boolean connected) {
        encoderConnected = connected;
    }

    // Para tests: simula el TOF desconectado
    public void setTofConnected(boolean connected) {
        tofConnected = connected;
    }

    // Para tests: el rotor se separa del encoder estos grados (backlash)
    public void setMotorBacklashDeg(double deg) {
        motorBacklashDeg = deg;
    }

    // Para tests: fuerza el TOF (null = sigue al angulo)
    public void setLowerLimitOverride(Boolean detected) {
        lowerLimitOverride = detected;
    }

    // Para tests: fuerza el switch de atras (null = sigue al angulo)
    public void setBackSwitchOverride(Boolean pressed) {
        backSwitchOverride = pressed;
    }
}
