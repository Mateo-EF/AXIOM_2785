// Description: Subsistema Garra (intake): abrir, comer con deteccion de pieza por corriente, manual.
// Authors: LamBot 3478
// Notes: La logica vive aqui; el hardware vive en IntakeIO. Los comandos solo "piden";
//        periodic() decide. Todo voltaje pasa por limitVolts() antes de llegar al motor.
//        Unico sensor: el encoder relativo del rotor (0 = posicion inicial al prender). El cero
//        se pone al encender el robot; un deploy lo conserva.

package frc.robot.subsystems.intake;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.IntakeConstants;

public class IntakeSubsystem extends SubsystemBase {

    // OPEN = abierta en neutro. HOLDING = tiene pieza. MANUAL solo en calibracion.
    // FAULT = falla enclavada hasta deshabilitar
    public enum State { NEUTRAL, OPENING, OPEN, CLOSING, HOLDING, MANUAL, FAULT }

    private static final String kPrefix = "Garra/";
    private static final String kZeroKey = kPrefix + "PonerCero";

    private final IntakeIO io;
    private final boolean calibration;
    // Pieza: la corriente debe quedarse alta kGrabDebounceSeconds seguidos
    private final Debouncer grabFilter =
            new Debouncer(IntakeConstants.kGrabDebounceSeconds, DebounceType.kRising);
    // Tiempo desde que empezo a cerrar (pico de arranque y timeout)
    private final Timer closeTimer = new Timer();
    // Tiempo desde que empezo a abrir (timeout por si algo la traba)
    private final Timer openTimer = new Timer();

    private State state = State.NEUTRAL;
    // Direccion del manual: +1 cerrar, -1 abrir, 0 quieto
    private double manualDir = 0.0;
    private double appliedVolts = 0.0;
    // Condicion de corriente de pieza activa este ciclo (sin filtrar)
    private boolean grabCondition = false;

    // Lecturas del ciclo: se leen una vez y todo el ciclo usa las mismas
    private double positionRot = 0.0;
    private double velocityRps = 0.0;
    private double currentAmps = 0.0;
    private double motorVolts = 0.0;
    private double tempCelsius = 0.0;
    private boolean ok = true;

    // Robot real: el modo calibracion sale de Constants
    public IntakeSubsystem(IntakeIO io) {
        this(io, IntakeConstants.kCalibration);
    }

    // Para tests: permite probar con y sin calibracion
    public IntakeSubsystem(IntakeIO io, boolean calibration) {
        this.io = io;
        this.calibration = calibration;
        readSensors();
        // Boton del dashboard para re-poner el cero (solo deshabilitado)
        SmartDashboard.putBoolean(kZeroKey, false);
        // Rangos y sentido: se publican una vez para revisarlos al calibrar
        SmartDashboard.putBoolean(kPrefix + "Config/Invertido", IntakeConstants.kInverted);
        SmartDashboard.putNumber(kPrefix + "Config/AbsMin", IntakeConstants.kAbsMinPos);
        SmartDashboard.putNumber(kPrefix + "Config/AbsMax", IntakeConstants.kAbsMaxPos);
        SmartDashboard.putNumber(kPrefix + "Config/TrabajoMin", IntakeConstants.kWorkMinPos);
        SmartDashboard.putNumber(kPrefix + "Config/TrabajoMax", IntakeConstants.kWorkMaxPos);
        SmartDashboard.putNumber(kPrefix + "Config/Abierta", IntakeConstants.kOpenPos);
        SmartDashboard.putNumber(kPrefix + "Config/Cerrada", IntakeConstants.kClosedPos);
        SmartDashboard.putNumber(kPrefix + "Config/CorrientePieza", IntakeConstants.kGrabCurrentAmps);
        SmartDashboard.putBoolean(kPrefix + "Config/CeroPuestoEnEsteArranque", io.isZeroSetThisBoot());
    }

    // Abrir bloqueado en el minimo del rango que aplica (absoluto en calibracion, de trabajo si no).
    // Sin posicion valida no se permite ningun sentido
    public static boolean isOpenBlocked(double positionRot, boolean calibration) {
        if (!Double.isFinite(positionRot)) {
            return true;
        }
        double min = calibration ? IntakeConstants.kAbsMinPos : IntakeConstants.kWorkMinPos;
        return positionRot <= min;
    }

    // Cerrar bloqueado en el maximo del rango que aplica
    public static boolean isCloseBlocked(double positionRot, boolean calibration) {
        if (!Double.isFinite(positionRot)) {
            return true;
        }
        double max = calibration ? IntakeConstants.kAbsMaxPos : IntakeConstants.kWorkMaxPos;
        return positionRot >= max;
    }

    // Limites de salida, siempre: sentido bloqueado -> 0 en ese sentido, frenado al acercarse a
    // un limite, y tope kMaxVolts
    public static double limitVolts(double volts, double positionRot, boolean calibration) {
        if (!Double.isFinite(volts)) {
            return 0.0;
        }
        double out = MathUtil.clamp(volts, -IntakeConstants.kMaxVolts, IntakeConstants.kMaxVolts);
        if (isOpenBlocked(positionRot, calibration)) {
            out = Math.max(out, 0.0);
        }
        if (isCloseBlocked(positionRot, calibration)) {
            out = Math.min(out, 0.0);
        }
        if (!Double.isFinite(positionRot)) {
            return out;
        }
        double min = calibration ? IntakeConstants.kAbsMinPos : IntakeConstants.kWorkMinPos;
        double max = calibration ? IntakeConstants.kAbsMaxPos : IntakeConstants.kWorkMaxPos;
        // Hacia un limite: el voltaje pedido se reduce con la distancia que falta
        if (out < 0.0) {
            out = -approachVolts(-out, positionRot - min);
        } else if (out > 0.0) {
            out = approachVolts(out, max - positionRot);
        }
        return out;
    }

    // Frenado al acercarse a un limite: fuera de la zona pasa el voltaje pedido (magnitud);
    // dentro baja en rampa lineal hasta kLimitCreepVolts justo en el limite
    public static double approachVolts(double magnitudeVolts, double distanceRot) {
        if (distanceRot >= IntakeConstants.kLimitSlowZonePos
                || magnitudeVolts <= IntakeConstants.kLimitCreepVolts) {
            return magnitudeVolts;
        }
        double fraction = Math.max(distanceRot, 0.0) / IntakeConstants.kLimitSlowZonePos;
        return IntakeConstants.kLimitCreepVolts
                + (magnitudeVolts - IntakeConstants.kLimitCreepVolts) * fraction;
    }

    // Control proporcional hacia una posicion, topado a kMoveMaxVolts
    public static double moveVolts(double targetRot, double positionRot) {
        return MathUtil.clamp(IntakeConstants.kP * (targetRot - positionRot),
                -IntakeConstants.kMoveMaxVolts, IntakeConstants.kMoveMaxVolts);
    }

    // Comer: empieza a cerrar. Devuelve true si se acepto
    public boolean requestClose() {
        // En calibracion no hay cierre automatico; ya cerrando o con pieza no se reinicia
        if (calibration || !canAcceptRequest()
                || state == State.CLOSING || state == State.HOLDING) {
            return false;
        }
        enterClosing();
        return true;
    }

    // Abrir: se acepta desde cualquier estado (HOLDING incluido) menos FAULT
    public boolean requestOpen() {
        if (calibration || !canAcceptRequest()) {
            return false;
        }
        enterOpening();
        return true;
    }

    // Manual (cada ciclo mientras se mantiene el gatillo), solo en calibracion. +1 cerrar, -1 abrir
    public void setManual(double dir) {
        if (!calibration || !canAcceptRequest()) {
            return;
        }
        manualDir = Math.signum(dir);
        state = State.MANUAL;
    }

    // Al soltar el gatillo: neutro
    public void releaseManual() {
        if (state == State.MANUAL) {
            enterNeutral();
        }
    }

    // Deshabilitado o en falla: se ignoran los pedidos
    private boolean canAcceptRequest() {
        return DriverStation.isEnabled() && state != State.FAULT;
    }

    private void enterNeutral() {
        state = State.NEUTRAL;
        manualDir = 0.0;
    }

    private void enterOpening() {
        state = State.OPENING;
        manualDir = 0.0;
        openTimer.restart();
    }

    // Reinicia el reloj del pico de arranque/timeout y el filtro de corriente
    private void enterClosing() {
        state = State.CLOSING;
        manualDir = 0.0;
        closeTimer.restart();
        grabFilter.calculate(false);
    }

    // Lee todos los sensores una vez
    private void readSensors() {
        positionRot = io.getPositionRot();
        velocityRps = io.getVelocityRps();
        currentAmps = io.getStatorCurrentAmps();
        motorVolts = io.getAppliedVolts();
        tempCelsius = io.getTempCelsius();
        ok = io.isOk();
    }

    // Deshabilitado: motor en neutro. HOLDING se conserva (auto -> teleop no suelta la pieza);
    // cualquier otro estado, FAULT incluido, vuelve a NEUTRAL
    private void handleDisabled() {
        if (state != State.HOLDING) {
            enterNeutral();
        }
        grabCondition = false;
        stopMotor();
    }

    // Sobretemperatura o motor sin config/respuesta: FAULT enclavado
    private void checkFaults() {
        if (tempCelsius >= IntakeConstants.kMaxTempCelsius || !ok) {
            state = State.FAULT;
            manualDir = 0.0;
        }
    }

    // Cambios de estado segun las lecturas del ciclo
    private void updateTransitions() {
        grabCondition = false;
        switch (state) {
            case OPENING -> {
                if (Math.abs(IntakeConstants.kOpenPos - positionRot) <= IntakeConstants.kPosTolerance) {
                    state = State.OPEN;
                } else if (openTimer.hasElapsed(IntakeConstants.kOpenTimeoutSeconds)) {
                    // No llego: algo la traba. Deja de empujar; el piloto puede volver a pedir
                    enterNeutral();
                }
            }
            case CLOSING -> updateClosing();
            case HOLDING -> {
                // La garra se cerro por completo: la pieza se salio
                if (reachedClosed()) {
                    enterOpening();
                }
            }
            default -> { }
        }
    }

    // Pieza por corriente (tras el pico de arranque); sin pieza o timeout, vuelve a abrir
    private void updateClosing() {
        boolean pastStartup = closeTimer.hasElapsed(IntakeConstants.kGrabIgnoreSeconds);
        grabCondition = pastStartup && currentAmps >= IntakeConstants.kGrabCurrentAmps;
        if (grabFilter.calculate(grabCondition)) {
            state = State.HOLDING;
        } else if (reachedClosed() || closeTimer.hasElapsed(IntakeConstants.kCloseTimeoutSeconds)) {
            enterOpening();
        }
    }

    private boolean reachedClosed() {
        return positionRot >= IntakeConstants.kClosedPos - IntakeConstants.kPosTolerance;
    }

    // Salida del estado actual
    private void applyOutput() {
        switch (state) {
            case OPENING -> applyVolts(moveVolts(IntakeConstants.kOpenPos, positionRot));
            // Cierra con voltaje fijo: asi llega con fuerza a la pieza y la corriente la delata
            case CLOSING -> applyVolts(IntakeConstants.kCloseVolts);
            // Con pieza no se persigue la referencia: solo el apriete fijo
            case HOLDING -> applyVolts(IntakeConstants.kHoldVolts);
            case MANUAL -> {
                if (manualDir == 0.0) {
                    stopMotor();
                } else {
                    applyVolts(manualDir * IntakeConstants.kManualVolts);
                }
            }
            case NEUTRAL, OPEN, FAULT -> stopMotor();
        }
    }

    // Unica salida de voltaje al motor: siempre pasa por limitVolts
    private void applyVolts(double volts) {
        appliedVolts = limitVolts(volts, positionRot, calibration);
        io.setVoltage(appliedVolts);
    }

    // Neutro con brake y salida 0
    private void stopMotor() {
        appliedVolts = 0.0;
        io.stop();
    }

    // Boton PonerCero: solo deshabilitado; habilitado se ignora. Siempre regresa a false
    private void checkZeroButton() {
        if (!SmartDashboard.getBoolean(kZeroKey, false)) {
            return;
        }
        if (DriverStation.isDisabled()) {
            io.zeroPosition();
            // Con otro cero las posiciones de antes ya no valen: no se sigue apretando
            enterNeutral();
            readSensors();
        }
        SmartDashboard.putBoolean(kZeroKey, false);
    }

    // Meta: abierta o cerrada mientras se mueve hacia alla; si no, la posicion actual
    public double getGoalRot() {
        return switch (state) {
            case OPENING, OPEN -> IntakeConstants.kOpenPos;
            case CLOSING -> IntakeConstants.kClosedPos;
            default -> positionRot;
        };
    }

    public boolean hasPiece() {
        return state == State.HOLDING;
    }

    public State getState() {
        return state;
    }

    public double getPositionRot() {
        return positionRot;
    }

    public double getAppliedVolts() {
        return appliedVolts;
    }

    public boolean isCalibration() {
        return calibration;
    }

    // Comer: un toque pide cerrar; el subsistema decide si hay pieza
    public Command closeCommand() {
        return runOnce(this::requestClose).withName("Garra comer");
    }

    // Abrir: un toque
    public Command openCommand() {
        return runOnce(this::requestOpen).withName("Garra abrir");
    }

    // Manual mientras el comando corre (calibracion); al terminar, neutro
    public Command manualCommand(double dir) {
        return run(() -> setManual(dir)).finallyDo(this::releaseManual).withName("Garra manual");
    }

    // Cada ciclo: lee sensores, luego seguridad (deshabilitado, fallas), luego estado, y publica
    @Override
    public void periodic() {
        readSensors();
        checkZeroButton();
        if (DriverStation.isDisabled()) {
            handleDisabled();
        } else {
            checkFaults();
            updateTransitions();
            applyOutput();
        }
        publish();
    }

    // La simulacion avanza un ciclo del robot
    @Override
    public void simulationPeriodic() {
        io.updateSim(TimedRobot.kDefaultPeriod);
    }

    private void publish() {
        double goal = getGoalRot();
        SmartDashboard.putString(kPrefix + "Estado", state.name());
        SmartDashboard.putBoolean(kPrefix + "Calibracion", calibration);
        SmartDashboard.putNumber(kPrefix + "PosicionRot", positionRot);
        SmartDashboard.putNumber(kPrefix + "MetaRot", goal);
        SmartDashboard.putNumber(kPrefix + "ErrorRot", goal - positionRot);
        SmartDashboard.putNumber(kPrefix + "VelocidadRps", velocityRps);
        SmartDashboard.putNumber(kPrefix + "Voltios", appliedVolts);
        SmartDashboard.putNumber(kPrefix + "VoltiosMotor", motorVolts);
        SmartDashboard.putNumber(kPrefix + "Corriente", currentAmps);
        SmartDashboard.putNumber(kPrefix + "TempC", tempCelsius);
        SmartDashboard.putBoolean(kPrefix + "TienePieza", hasPiece());
        SmartDashboard.putBoolean(kPrefix + "PicoCorriente", grabCondition);
        SmartDashboard.putBoolean(kPrefix + "AbrirBloqueado", isOpenBlocked(positionRot, calibration));
        SmartDashboard.putBoolean(kPrefix + "CerrarBloqueado", isCloseBlocked(positionRot, calibration));
        SmartDashboard.putBoolean(kPrefix + "EnRangoDeTrabajo",
                positionRot >= IntakeConstants.kWorkMinPos && positionRot <= IntakeConstants.kWorkMaxPos);
        SmartDashboard.putBoolean(kPrefix + "MotorOK", ok);
    }
}
