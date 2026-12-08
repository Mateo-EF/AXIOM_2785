// Description: IO falsa de la Garra para simulacion y tests.
// Authors: LamBot 3478
// Notes: Modelo simple sin inercia: velocidad = volts / kSimVoltsPerRotPerSec. Es determinista y
//        queda dentro del rango absoluto. Una pieza detiene el cierre y sube la corriente.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOSim implements IntakeIO {

    private double volts = 0.0;
    // Neutro con brake: la garra no se mueve
    private boolean neutral = true;
    private double positionRot = 0.0;
    private double velocityRps = 0.0;
    private double tempCelsius = 25.0;
    private boolean ok = true;
    // null = sin pieza; si hay, la garra no puede cerrar mas alla de esta posicion
    private Double piecePos = null;
    // null = corriente del modelo; si no, la fuerza el test
    private Double currentOverrideAmps = null;
    private int zeroCount = 0;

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

    // Integra el modelo. Neutro o 0 V = quieto (brake)
    @Override
    public void updateSim(double dtSeconds) {
        if (neutral || volts == 0.0) {
            velocityRps = 0.0;
            return;
        }
        velocityRps = volts / IntakeConstants.kSimVoltsPerRotPerSec;
        double next = positionRot + velocityRps * dtSeconds;
        // La pieza frena el cierre si la garra esta antes de ella
        if (piecePos != null && positionRot <= piecePos && next > piecePos) {
            next = piecePos;
        }
        next = MathUtil.clamp(next, IntakeConstants.kAbsMinPos, IntakeConstants.kAbsMaxPos);
        if (next != positionRot + velocityRps * dtSeconds) {
            velocityRps = 0.0;
        }
        positionRot = next;
    }

    @Override
    public double getPositionRot() {
        return positionRot;
    }

    @Override
    public double getVelocityRps() {
        return velocityRps;
    }

    // Empujando contra la pieza: el motor llega a su limite de stator; libre: 0
    @Override
    public double getStatorCurrentAmps() {
        if (currentOverrideAmps != null) {
            return currentOverrideAmps;
        }
        return isPushingPiece() ? IntakeConstants.kStatorCurrentLimitAmps : 0.0;
    }

    private boolean isPushingPiece() {
        return piecePos != null && !neutral && volts > 0.0 && positionRot >= piecePos;
    }

    @Override
    public double getAppliedVolts() {
        return neutral ? 0.0 : volts;
    }

    @Override
    public double getTempCelsius() {
        return tempCelsius;
    }

    @Override
    public boolean isOk() {
        return ok;
    }

    @Override
    public void zeroPosition() {
        positionRot = 0.0;
        zeroCount++;
    }

    // En simulacion siempre arranca en 0
    @Override
    public boolean isZeroSetThisBoot() {
        return true;
    }

    // Ultimo voltaje recibido
    public double getVolts() {
        return volts;
    }

    public boolean isNeutral() {
        return neutral;
    }

    // Veces que se llamo zeroPosition()
    public int getZeroCount() {
        return zeroCount;
    }

    // Para tests: pone una pieza en esa posicion (null = sin pieza)
    public void setPiecePos(Double piecePos) {
        this.piecePos = piecePos;
    }

    // Para tests: fuerza la corriente (null = sigue al modelo)
    public void setCurrentOverrideAmps(Double amps) {
        currentOverrideAmps = amps;
    }

    // Para tests: pone la garra en una posicion
    public void setPositionRot(double positionRot) {
        this.positionRot = positionRot;
        velocityRps = 0.0;
    }

    public void setTempCelsius(double tempCelsius) {
        this.tempCelsius = tempCelsius;
    }

    public void setOk(boolean ok) {
        this.ok = ok;
    }
}
