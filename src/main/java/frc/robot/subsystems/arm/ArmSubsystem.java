// Description: Subsistema Brazo: niveles con perfil trapezoidal, manual y fallas enclavadas.
// Authors: LamBot 3478
// Notes: La logica vive aqui; el hardware vive en ArmIO. Los comandos solo "piden";
//        periodic() decide. Todo voltaje pasa por limitVolts() antes de llegar al motor.
//        Fuente de verdad: el CANcoder del pivote. El rotor solo se publica como referencia.

package frc.robot.subsystems.arm;

import java.util.function.DoubleSupplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.OperatorConstants;

public class ArmSubsystem extends SubsystemBase {

    // FLOOR/MID/UP = ir y sostener ese nivel. BREAK = falla enclavada hasta deshabilitar
    public enum State { NEUTRAL, FLOOR, MID, UP, MANUAL, BREAK }

    private static final String kPrefix = "Brazo/";
    // Dibujo del brazo en el dashboard (metros, solo visual)
    private static final double kMechanismSize = 2.0;
    private static final double kMechanismArmLength = 0.8;

    private static final TrapezoidProfile.Constraints kUpConstraints = new TrapezoidProfile.Constraints(
            ArmConstants.kMaxVelDegPerSec, ArmConstants.kMaxAccelDegPerSecSq);
    private static final TrapezoidProfile.Constraints kDownConstraints = new TrapezoidProfile.Constraints(
            ArmConstants.kMaxVelDownDegPerSec, ArmConstants.kMaxAccelDownDegPerSecSq);

    private final ArmIO io;
    private final boolean calibration;
    // True si los limites por angulo NO aplican (calibracion sin kEncoderLimitsInCalibration)
    private final boolean ignoreAngleLimits;
    // Perfil trapezoidal + PID en grados: sube suave y sostiene la meta
    private final ProfiledPIDController pid = new ProfiledPIDController(
            ArmConstants.kP, ArmConstants.kI, ArmConstants.kD,
            kUpConstraints);
    // PID de la bajada lenta tras un atasco (sigue un setpoint que baja a velocidad fija)
    private final PIDController faultPid =
            new PIDController(ArmConstants.kP, ArmConstants.kI, ArmConstants.kD);
    // kG compensa el peso, kV la velocidad pedida (grados/s), kS la friccion
    private final ArmFeedforward feedforward =
            new ArmFeedforward(ArmConstants.kS, ArmConstants.kG, ArmConstants.kV);
    // Filtro del TOF: sube al instante, baja solo tras kTofHoldSeconds sin ver el brazo
    private final Debouncer lowerLimitFilter =
            new Debouncer(ArmConstants.kTofHoldSeconds, DebounceType.kFalling);
    private final Timer jamTimer = new Timer();
    private final Timer faultTimer = new Timer();
    private final Mechanism2d mechanism = new Mechanism2d(kMechanismSize, kMechanismSize);
    private final MechanismLigament2d armLigament = mechanism
            .getRoot("Pivote", kMechanismSize / 2.0, kMechanismSize / 2.0)
            .append(new MechanismLigament2d("Brazo", kMechanismArmLength, 0.0));

    private State state = State.NEUTRAL;
    // Stick del manual ya con zona muerta; positivo = subir
    private double manualInput = 0.0;
    private double appliedVolts = 0.0;
    private boolean jammed = false;
    // True mientras baja lento tras un atasco; false = BREAK con motor en neutro
    private boolean faultDescending = false;
    private double faultStartDeg = 0.0;
    private double faultSetpointDeg = 0.0;
    // El rotor arranca en 0 al prender: este offset lo iguala al encoder en la primera lectura
    // buena, asi la diferencia que crece despues es la holgura (backlash)
    private double motorOffsetDeg = 0.0;
    private boolean motorOffsetSet = false;
    // Para avisar una sola vez cuando el TOF se desconecta
    private boolean tofWarned = false;
    // Causa de la ultima entrada a BREAK; no se borra al deshabilitar
    private String lastFault = "NINGUNA";

    // Lecturas del ciclo: se leen una vez y todo el ciclo usa las mismas
    private double rawEncoderDeg = 0.0;
    private double angleDeg = 0.0;
    private double motorAngleDeg = 0.0;
    private double velocityDegPerSec = 0.0;
    private double leaderCurrentAmps = 0.0;
    private double followerCurrentAmps = 0.0;
    private double leaderVelocityRps = 0.0;
    private double followerVelocityRps = 0.0;
    private double leaderVolts = 0.0;
    private double followerVolts = 0.0;
    private double tofRangeMm = 0.0;
    private boolean tofRangeValid = false;
    private boolean tofConnected = true;
    private boolean encoderOk = true;
    private boolean lowerLimit = false;
    // Lectura del TOF de este ciclo, sin filtrar (para ver el parpadeo en el dashboard)
    private boolean lowerLimitRaw = false;
    private boolean tofIgnoredByAngle = false;
    private boolean backSwitch = false;

    // Robot real: el modo calibracion sale de Constants
    public ArmSubsystem(ArmIO io) {
        this(io, ArmConstants.kCalibration);
    }

    // Para tests: permite probar con y sin calibracion
    public ArmSubsystem(ArmIO io, boolean calibration) {
        this(io, calibration, ArmConstants.kEncoderLimitsInCalibration);
    }

    // Para tests: tambien elige si en calibracion aplican los limites por angulo
    public ArmSubsystem(ArmIO io, boolean calibration, boolean encoderLimitsInCalibration) {
        this.io = io;
        this.calibration = calibration;
        this.ignoreAngleLimits = calibration && !encoderLimitsInCalibration;
        readSensors();
        holdCurrentAngle();
        SmartDashboard.putData(kPrefix + "Mecanismo", mechanism);
        // Banderas de sentido: se publican una vez para revisarlas al calibrar
        SmartDashboard.putBoolean(kPrefix + "Config/LiderInvertido", ArmConstants.kLeaderInverted);
        SmartDashboard.putBoolean(kPrefix + "Config/SeguidorOpuesto", ArmConstants.kFollowerOpposesLeader);
        SmartDashboard.putBoolean(kPrefix + "Config/EncoderInvertido", ArmConstants.kEncoderInverted);
        SmartDashboard.putBoolean(kPrefix + "Config/SwitchActivoEnBajo", ArmConstants.kSwitchPressedIsLow);
        SmartDashboard.putNumber(kPrefix + "Config/OffsetEncoderDeg", ArmConstants.kEncoderOffsetDeg);
    }

    // Angulo del brazo = crudo - offset, envuelto a -180..180 (el offset vive en codigo)
    public static double angleFromEncoder(double rawDeg, double offsetDeg) {
        return MathUtil.inputModulus(rawDeg - offsetDeg, -180.0, 180.0);
    }

    // Limites de salida, siempre: tope de voltaje, y sensores/limites que bloquean un sentido.
    // Con el sentido de subir bloqueado solo se permite el voltaje de sostener. Pasado la
    // vertical sostener es negativo (la gravedad jala hacia atras): tambien se respeta
    public static double limitVolts(double volts, double maxVolts, double holdVolts,
                                    boolean upBlocked, boolean downBlocked) {
        double out = volts;
        if (upBlocked) {
            out = Math.min(out, holdVolts);
        }
        if (downBlocked) {
            out = Math.max(out, 0.0);
        }
        double cap = Math.min(Math.abs(maxVolts), ArmConstants.kMaxVolts);
        return MathUtil.clamp(out, -cap, cap);
    }

    // Subir bloqueado: switch de atras, O el encoder en el angulo maximo (si aplican los
    // limites por angulo)
    public static boolean isUpBlocked(boolean backSwitch, boolean ignoreAngleLimits, double angleDeg) {
        return backSwitch || (!ignoreAngleLimits && angleDeg >= ArmConstants.kMaxAngleDeg);
    }

    // Bajar bloqueado: el TOF ve el brazo, O el encoder en el angulo minimo (si aplican los
    // limites por angulo). Sin limites por angulo y sin TOF no hay ningun limite de abajo
    // confiable: no se permite bajar
    public static boolean isDownBlocked(boolean lowerLimit, boolean tofConnected,
                                        boolean ignoreAngleLimits, double angleDeg) {
        if (lowerLimit) {
            return true;
        }
        if (ignoreAngleLimits) {
            return !tofConnected;
        }
        return angleDeg <= ArmConstants.kMinAngleDeg;
    }

    // El TOF solo puede ver el brazo cerca de abajo. Sin limites por angulo (encoder aun sin
    // calibrar) no se puede juzgar con el angulo: se le cree siempre
    public static boolean isTofPlausible(boolean ignoreAngleLimits, double angleDeg) {
        return ignoreAngleLimits || angleDeg <= ArmConstants.kTofMaxAngleDeg;
    }

    // Angulo de cada nivel; NaN si el estado no es un nivel
    public static double positionDeg(State level) {
        return switch (level) {
            case FLOOR -> ArmConstants.kPositionFloorDeg;
            case MID -> ArmConstants.kPositionMidDeg;
            case UP -> ArmConstants.kPositionUpDeg;
            default -> Double.NaN;
        };
    }

    // Stick crudo del Xbox -> entrada del manual (positivo = subir)
    public static double stickToUpInput(double rawStick) {
        return OperatorConstants.kInvertArmAxis ? -rawStick : rawStick;
    }

    // Pide ir a un nivel (FLOOR, MID o UP). Devuelve true si se acepto
    public boolean requestPosition(State level) {
        double goal = positionDeg(level);
        // Calibracion: sin angulo confiable no hay niveles. BREAK o deshabilitado: nada
        if (calibration || !canAcceptRequest() || Double.isNaN(goal)) {
            return false;
        }
        readSensors();
        state = level;
        goal = clampAngle(goal);
        // Subir y bajar usan perfiles distintos: la bajada va mas lenta
        pid.setConstraints(goal < angleDeg ? kDownConstraints : kUpConstraints);
        pid.reset(angleDeg, velocityDegPerSec);
        pid.setGoal(goal);
        return true;
    }

    // Manual (cada ciclo mientras el manual esta activo). Entrada -1..1, positivo = subir
    public void setManual(double upInput) {
        if (!canAcceptRequest()) {
            return;
        }
        manualInput = MathUtil.applyDeadband(MathUtil.clamp(upInput, -1.0, 1.0),
                ArmConstants.kManualDeadband);
        state = State.MANUAL;
    }

    // Al salir del manual: queda en NEUTRAL sosteniendo donde esta
    public void releaseManual() {
        if (state == State.MANUAL) {
            // Lectura fresca: se sostiene donde esta ahora, no donde estaba el ciclo anterior
            readSensors();
            enterNeutral();
        }
    }

    // Deshabilitado o en falla: se ignoran los pedidos
    private boolean canAcceptRequest() {
        return DriverStation.isEnabled() && state != State.BREAK;
    }

    // En 0: angulo dentro del margen o el TOF ve el brazo
    private boolean isAtZero() {
        return lowerLimit || Math.abs(angleDeg) <= ArmConstants.kAtZeroToleranceDeg;
    }

    // Toda meta queda dentro del rango permitido
    private static double clampAngle(double deg) {
        return MathUtil.clamp(deg, ArmConstants.kMinAngleDeg, ArmConstants.kMaxAngleDeg);
    }

    private static boolean isLevel(State s) {
        return s == State.FLOOR || s == State.MID || s == State.UP;
    }

    private void enterNeutral() {
        state = State.NEUTRAL;
        manualInput = 0.0;
        holdCurrentAngle();
    }

    // Meta = angulo actual, sin velocidad: el lazo sostiene el brazo donde quedo
    private void holdCurrentAngle() {
        pid.reset(angleDeg, 0.0);
        pid.setGoal(clampAngle(angleDeg));
    }

    // Entra a BREAK. descend = bajar lento (atasco calibrado); si no, motor en neutro
    private void enterBreak(boolean descend, String cause) {
        if (state != State.BREAK) {
            // Se guarda la causa con los datos del momento: BREAK se limpia al deshabilitar,
            // pero esto se queda en el dashboard y en el log del Driver Station
            lastFault = String.format("%s | angulo %.1f, meta %.1f, voltios %.2f, corriente %.1f A, t=%.1f s",
                    cause, angleDeg, getGoalDeg(), appliedVolts, leaderCurrentAmps, Timer.getFPGATimestamp());
            DriverStation.reportWarning("Brazo en BREAK: " + lastFault, false);
            faultTimer.restart();
            faultStartDeg = angleDeg;
            faultSetpointDeg = angleDeg;
            faultPid.reset();
        }
        state = State.BREAK;
        manualInput = 0.0;
        faultDescending = descend;
    }

    // Lee todos los sensores una vez
    private void readSensors() {
        rawEncoderDeg = io.getEncoderAbsoluteDeg();
        angleDeg = angleFromEncoder(rawEncoderDeg, ArmConstants.kEncoderOffsetDeg);
        velocityDegPerSec = io.getEncoderVelocityDegPerSec();
        encoderOk = io.isEncoderOk();
        double rawMotorDeg = io.getMotorAngleDeg();
        if (!motorOffsetSet && encoderOk) {
            motorOffsetDeg = angleDeg - rawMotorDeg;
            motorOffsetSet = true;
        }
        motorAngleDeg = rawMotorDeg + motorOffsetDeg;
        lowerLimitRaw = io.isLowerLimitDetected();
        // El encoder manda: con el brazo arriba el TOF no puede estar viendo el brazo (ve la
        // garra, la pieza u otra cosa), asi que esa lectura no cuenta como limite de abajo
        tofIgnoredByAngle = lowerLimitRaw && !isTofPlausible(ignoreAngleLimits, angleDeg);
        lowerLimit = lowerLimitFilter.calculate(lowerLimitRaw && !tofIgnoredByAngle);
        backSwitch = io.isBackSwitchPressed();
        tofRangeMm = io.getTofRangeMm();
        tofRangeValid = io.isTofRangeValid();
        tofConnected = io.isTofConnected();
        leaderCurrentAmps = io.getStatorCurrentAmps();
        followerCurrentAmps = io.getFollowerStatorCurrentAmps();
        leaderVelocityRps = io.getLeaderVelocityRps();
        followerVelocityRps = io.getFollowerVelocityRps();
        leaderVolts = io.getLeaderAppliedVolts();
        followerVolts = io.getFollowerAppliedVolts();
    }

    // TOF desconectado no es BREAK (el encoder protege fuera de calibracion), pero se avisa
    private void checkTofConnection() {
        if (tofConnected) {
            tofWarned = false;
        } else if (!tofWarned) {
            tofWarned = true;
            DriverStation.reportWarning("Brazo: el TOF no responde. Sin limite de abajo por sensor"
                    + (ignoreAngleLimits ? "; sin limites por angulo no se permite bajar" : ""), false);
        }
    }

    // Deshabilitado: motor en neutro, NEUTRAL, limpia BREAK y sostiene el angulo al habilitar
    private void handleDisabled() {
        state = State.NEUTRAL;
        jammed = false;
        faultDescending = false;
        manualInput = 0.0;
        resetJamTimer();
        stopMotor();
        holdCurrentAngle();
    }

    // Encoder sin lectura o los dos limites a la vez: neutro de inmediato. Atasco: BREAK
    private void checkFaults() {
        if (!encoderOk) {
            enterBreak(false, "ENCODER SIN LECTURA");
            return;
        }
        if (lowerLimit && backSwitch) {
            enterBreak(false, "TOF Y SWITCH DE ATRAS A LA VEZ");
            return;
        }
        if (state != State.BREAK && isJamDetected()) {
            jammed = true;
            // En calibracion no hay angulo confiable para bajar: solo se apaga
            enterBreak(!calibration, "ATASCO");
        }
    }

    // Atasco: deberia moverse, pero hay corriente alta, casi no avanza y hay voltaje,
    // sostenido kJamSeconds
    private boolean isJamDetected() {
        boolean condition = isCommandedToMove()
                && leaderCurrentAmps >= ArmConstants.kJamCurrentAmps
                && Math.abs(velocityDegPerSec) < ArmConstants.kJamMaxVelDegPerSec
                && Math.abs(appliedVolts) >= ArmConstants.kJamMinVolts;
        if (!condition) {
            resetJamTimer();
            return false;
        }
        if (!jamTimer.isRunning()) {
            jamTimer.restart();
        }
        return jamTimer.hasElapsed(ArmConstants.kJamSeconds);
    }

    // Sostener un brazo pesado en su meta se ve igual que un atasco (corriente sin
    // movimiento). Solo cuenta si deberia moverse: stick en manual, o lejos de la meta
    private boolean isCommandedToMove() {
        if (state == State.MANUAL) {
            return manualInput != 0.0;
        }
        return isClosedLoop()
                && Math.abs(pid.getGoal().position - angleDeg) > ArmConstants.kToleranceDeg;
    }

    private void resetJamTimer() {
        jamTimer.stop();
        jamTimer.reset();
    }

    // Ejecuta el estado actual
    private void runState() {
        switch (state) {
            case NEUTRAL -> runNeutral();
            case FLOOR, MID, UP -> applyVolts(closedLoopVolts(), ArmConstants.kMaxVolts);
            case MANUAL -> applyVolts(manualVolts(), ArmConstants.kMaxVolts);
            case BREAK -> runBreak();
        }
    }

    // Sostiene donde quedo; en calibracion no hay lazo: motor en neutro (brake)
    private void runNeutral() {
        if (calibration) {
            stopMotor();
        } else {
            applyVolts(closedLoopVolts(), ArmConstants.kMaxVolts);
        }
    }

    // PID sobre el perfil + feedforward con la velocidad del setpoint
    private double closedLoopVolts() {
        double pidVolts = pid.calculate(angleDeg);
        return pidVolts + feedforward.calculate(gravityAngleRad(), pid.getSetpoint().velocity);
    }

    // Manual: stick al cuadrado (mas control fino con poco stick) * kManualMaxVolts, mas kG
    // (sin kG en calibracion)
    private double manualVolts() {
        double shaped = Math.copySign(manualInput * manualInput, manualInput);
        return shaped * ArmConstants.kManualMaxVolts + holdVolts();
    }

    // Tras un atasco: setpoint que baja lento con voltaje topado, hasta el cero o el tiempo limite
    private void runBreak() {
        if (!faultDescending) {
            stopMotor();
            return;
        }
        if (isAtZero() || faultTimer.hasElapsed(ArmConstants.kFaultDescendTimeoutSec)) {
            faultDescending = false;
            stopMotor();
            return;
        }
        faultSetpointDeg = Math.max(ArmConstants.kMinAngleDeg,
                faultStartDeg - ArmConstants.kFaultDescendDegPerSec * faultTimer.get());
        double volts = faultPid.calculate(angleDeg, faultSetpointDeg)
                + feedforward.calculate(gravityAngleRad(), -ArmConstants.kFaultDescendDegPerSec);
        applyVolts(volts, ArmConstants.kFaultMaxVolts);
    }

    // Angulo real respecto a la horizontal, en radianes, para el coseno de kG
    private double gravityAngleRad() {
        return Math.toRadians(angleDeg + ArmConstants.kHorizontalOffsetDeg);
    }

    // Voltaje que sostiene el peso del brazo (0 en calibracion: kG aun no se conoce)
    private double holdVolts() {
        return calibration ? 0.0 : ArmConstants.kG * Math.cos(gravityAngleRad());
    }

    private boolean upBlocked() {
        return isUpBlocked(backSwitch, ignoreAngleLimits, angleDeg);
    }

    private boolean downBlocked() {
        return isDownBlocked(lowerLimit, tofConnected, ignoreAngleLimits, angleDeg);
    }

    // Unica salida de voltaje al motor: siempre pasa por limitVolts
    private void applyVolts(double volts, double maxVolts) {
        appliedVolts = limitVolts(volts, maxVolts, holdVolts(), upBlocked(), downBlocked());
        io.setVoltage(appliedVolts);
    }

    // Neutro con brake y salida 0
    private void stopMotor() {
        appliedVolts = 0.0;
        io.stop();
    }

    // True si el lazo cerrado esta activo (meta valida para el dashboard)
    private boolean isClosedLoop() {
        if (isLevel(state)) {
            return true;
        }
        return state == State.NEUTRAL && !calibration;
    }

    // Meta: nivel o angulo sostenido; en la bajada de falla, el minimo; si no, el angulo actual
    public double getGoalDeg() {
        if (isClosedLoop()) {
            return pid.getGoal().position;
        }
        return state == State.BREAK && faultDescending ? ArmConstants.kMinAngleDeg : angleDeg;
    }

    // Setpoint del perfil (o de la bajada de falla); si no hay lazo, el angulo actual
    public double getSetpointDeg() {
        if (isClosedLoop()) {
            return pid.getSetpoint().position;
        }
        return state == State.BREAK && faultDescending ? faultSetpointDeg : angleDeg;
    }

    // En meta: hay un nivel pedido y el error esta dentro de kToleranceDeg
    public boolean isAtGoal() {
        return isLevel(state) && Math.abs(getGoalDeg() - angleDeg) <= ArmConstants.kToleranceDeg;
    }

    public State getState() {
        return state;
    }

    public double getAngleDeg() {
        return angleDeg;
    }

    // Angulo segun los motores menos angulo del encoder: cuanto juego tiene la reduccion
    public double getBacklashDeg() {
        return motorAngleDeg - angleDeg;
    }

    public double getAppliedVolts() {
        return appliedVolts;
    }

    public boolean isJammed() {
        return jammed;
    }

    public boolean isCalibration() {
        return calibration;
    }

    // Comando de un toque: solo pide el nivel
    public Command positionCommand(State level) {
        return runOnce(() -> requestPosition(level)).withName("Brazo " + level.name());
    }

    // Manual mientras el comando corre; al terminar pide NEUTRAL
    public Command manualCommand(DoubleSupplier stick) {
        return run(() -> setManual(stickToUpInput(stick.getAsDouble())))
                .finallyDo(this::releaseManual).withName("Brazo manual");
    }

    // Cada ciclo: lee sensores, luego seguridad (deshabilitado, fallas), luego estado, y publica
    @Override
    public void periodic() {
        readSensors();
        checkTofConnection();
        if (DriverStation.isDisabled()) {
            handleDisabled();
        } else {
            checkFaults();
            runState();
        }
        publish();
    }

    // La simulacion avanza un ciclo del robot
    @Override
    public void simulationPeriodic() {
        io.updateSim(TimedRobot.kDefaultPeriod);
    }

    private void publish() {
        armLigament.setAngle(angleDeg);
        SmartDashboard.putString(kPrefix + "Estado", state.name());
        SmartDashboard.putBoolean(kPrefix + "Calibracion", calibration);
        SmartDashboard.putBoolean(kPrefix + "LimitesPorAngulo", !ignoreAngleLimits);
        SmartDashboard.putNumber(kPrefix + "AnguloDeg", angleDeg);
        SmartDashboard.putNumber(kPrefix + "EncoderCrudoDeg", rawEncoderDeg);
        SmartDashboard.putNumber(kPrefix + "AnguloMotoresDeg", motorAngleDeg);
        SmartDashboard.putNumber(kPrefix + "HolguraDeg", getBacklashDeg());
        SmartDashboard.putNumber(kPrefix + "MetaDeg", getGoalDeg());
        SmartDashboard.putNumber(kPrefix + "SetpointDeg", getSetpointDeg());
        SmartDashboard.putNumber(kPrefix + "ErrorDeg", getGoalDeg() - angleDeg);
        SmartDashboard.putBoolean(kPrefix + "EnMeta", isAtGoal());
        SmartDashboard.putNumber(kPrefix + "VelocidadDegPorSeg", velocityDegPerSec);
        SmartDashboard.putNumber(kPrefix + "Voltios", appliedVolts);
        SmartDashboard.putNumber(kPrefix + "CorrienteLider", leaderCurrentAmps);
        SmartDashboard.putNumber(kPrefix + "CorrienteSeguidor", followerCurrentAmps);
        SmartDashboard.putNumber(kPrefix + "VelocidadLiderRps", leaderVelocityRps);
        SmartDashboard.putNumber(kPrefix + "VelocidadSeguidorRps", followerVelocityRps);
        SmartDashboard.putNumber(kPrefix + "VoltiosLider", leaderVolts);
        SmartDashboard.putNumber(kPrefix + "VoltiosSeguidor", followerVolts);
        SmartDashboard.putBoolean(kPrefix + "LimiteAbajoTOF", lowerLimit);
        SmartDashboard.putBoolean(kPrefix + "LimiteAbajoTOFCrudo", lowerLimitRaw);
        SmartDashboard.putBoolean(kPrefix + "TofIgnoradoPorAngulo", tofIgnoredByAngle);
        SmartDashboard.putBoolean(kPrefix + "LimiteAtrasSwitch", backSwitch);
        SmartDashboard.putNumber(kPrefix + "TofRangoMm", tofRangeMm);
        SmartDashboard.putBoolean(kPrefix + "TofValido", tofRangeValid);
        SmartDashboard.putBoolean(kPrefix + "TofConectado", tofConnected);
        SmartDashboard.putBoolean(kPrefix + "EncoderOK", encoderOk);
        SmartDashboard.putBoolean(kPrefix + "Atasco", jammed);
        SmartDashboard.putString(kPrefix + "UltimaFalla", lastFault);
        SmartDashboard.putBoolean(kPrefix + "SubirBloqueado", upBlocked());
        SmartDashboard.putBoolean(kPrefix + "BajarBloqueado", downBlocked());
    }
}
