// Description: Pruebas de estados, deteccion de pieza, limites y fallas de la Garra.
// Authors: LamBot 3478
// Notes: Usa la IO falsa (IntakeIOSim): ningun test crea un TalonFX real. Todo sale de
//        IntakeConstants para que las pruebas sigan validas cuando se calibre.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.function.BooleanSupplier;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem.State;

public class IntakeSubsystemTest {

    private static final double kEpsilon = 1e-9;
    private static final double kLoopSeconds = 0.02;
    // Tiempo suficiente para cruzar todo el rango absoluto, con margen
    private static final double kTravelSeconds = 5.0;
    // Pieza a la mitad entre abierta y cerrada
    private static final double kPiecePos = (IntakeConstants.kOpenPos + IntakeConstants.kClosedPos) / 2.0;
    // Lo que la garra avanza en un ciclo con el manual (el modelo no tiene inercia)
    private static final double kManualStepRot =
            IntakeConstants.kManualVolts / IntakeConstants.kSimVoltsPerRotPerSec * kLoopSeconds;

    private IntakeIOSim io;
    private IntakeSubsystem intake;

    @BeforeEach
    public void setUp() {
        assertTrue(HAL.initialize(500, 0), "no se pudo inicializar el HAL");
        SimHooks.pauseTiming();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        io = new IntakeIOSim();
        setEnabled(true);
        // Por defecto ya calibrada; cada prueba de calibracion crea la suya
        createIntake(false);
    }

    @AfterEach
    public void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private void createIntake(boolean calibration) {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        intake = new IntakeSubsystem(io, calibration);
    }

    private void setEnabled(boolean enabled) {
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    // Avanza el reloj ciclo por ciclo (20 ms), como el robot real
    private void runFor(double seconds) {
        int cycles = (int) Math.round(seconds / kLoopSeconds);
        for (int i = 0; i < cycles; i++) {
            SimHooks.stepTiming(kLoopSeconds);
            CommandScheduler.getInstance().run();
        }
    }

    // Avanza hasta que se cumpla la condicion o pase el tiempo; devuelve si se cumplio
    private boolean runUntil(BooleanSupplier condition, double maxSeconds) {
        int cycles = (int) Math.round(maxSeconds / kLoopSeconds);
        for (int i = 0; i < cycles && !condition.getAsBoolean(); i++) {
            SimHooks.stepTiming(kLoopSeconds);
            CommandScheduler.getInstance().run();
        }
        return condition.getAsBoolean();
    }

    // Abre desde donde este y espera OPEN
    private void openAndWait() {
        assertTrue(intake.requestOpen(), "abrir rechazado");
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds), "no llego a OPEN");
    }

    // Abre, pone una pieza y come hasta HOLDING
    private void grabPiece() {
        openAndWait();
        io.setPiecePos(kPiecePos);
        assertTrue(intake.requestClose(), "comer rechazado");
        assertTrue(runUntil(intake::hasPiece, kTravelSeconds), "no detecto la pieza");
    }

    // --- Arranque ---

    // Al habilitar no se mueve sola: espera el primer pedido del piloto
    @Test
    public void startsNeutralAndDoesNotMoveWhenEnabled() {
        setEnabled(false);
        createIntake(false);
        runFor(0.2);
        setEnabled(true);
        runFor(1.0);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
        assertEquals(0.0, io.getAppliedVolts(), kEpsilon);
        assertEquals(0.0, io.getPositionRot(), kEpsilon);
        assertFalse(intake.hasPiece());
    }

    // --- Abrir ---

    @Test
    public void openReachesOpenPosAndGoesNeutral() {
        openAndWait();
        assertEquals(IntakeConstants.kOpenPos, io.getPositionRot(), IntakeConstants.kPosTolerance);
        assertTrue(io.isNeutral());
        double pos = io.getPositionRot();
        runFor(1.0);
        assertEquals(State.OPEN, intake.getState());
        assertEquals(pos, io.getPositionRot(), kEpsilon);
    }

    // --- Comer con y sin pieza ---

    // Con pieza: HOLDING con el apriete fijo, sin perseguir la referencia de cerrada
    @Test
    public void closeWithPieceHoldsWithFixedVolts() {
        grabPiece();
        runFor(1.0);
        assertEquals(State.HOLDING, intake.getState());
        assertTrue(intake.hasPiece());
        assertEquals(IntakeConstants.kHoldVolts, io.getVolts(), kEpsilon);
        assertEquals(IntakeConstants.kHoldVolts, intake.getAppliedVolts(), kEpsilon);
        assertEquals(kPiecePos, io.getPositionRot(), kEpsilon);
        assertTrue(SmartDashboard.getBoolean("Garra/TienePieza", false));
    }

    // Sin pieza: llega a la referencia de cerrada y vuelve a abrir sola
    @Test
    public void closeWithoutPieceReopens() {
        openAndWait();
        assertTrue(intake.requestClose());
        double maxPos = io.getPositionRot();
        for (int i = 0; i < 500 && intake.getState() == State.CLOSING; i++) {
            runFor(kLoopSeconds);
            maxPos = Math.max(maxPos, io.getPositionRot());
        }
        assertEquals(State.OPENING, intake.getState());
        assertTrue(maxPos >= IntakeConstants.kClosedPos - IntakeConstants.kPosTolerance);
        assertTrue(maxPos <= IntakeConstants.kWorkMaxPos);
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds));
        assertFalse(intake.hasPiece());
    }

    // El pico de arranque dentro de kGrabIgnoreSeconds no cuenta como pieza
    @Test
    public void startupCurrentSpikeIsIgnored() {
        openAndWait();
        io.setCurrentOverrideAmps(IntakeConstants.kStatorCurrentLimitAmps);
        assertTrue(intake.requestClose());
        runFor(IntakeConstants.kGrabIgnoreSeconds - 2 * kLoopSeconds);
        assertEquals(State.CLOSING, intake.getState());
        io.setCurrentOverrideAmps(null);
        assertTrue(runUntil(() -> intake.getState() != State.CLOSING, kTravelSeconds));
        assertEquals(State.OPENING, intake.getState());
    }

    // Un pico mas corto que kGrabDebounceSeconds tampoco cuenta
    @Test
    public void shortCurrentSpikeIsIgnored() {
        openAndWait();
        assertTrue(intake.requestClose());
        runFor(IntakeConstants.kGrabIgnoreSeconds + kLoopSeconds);
        io.setCurrentOverrideAmps(IntakeConstants.kStatorCurrentLimitAmps);
        runFor(IntakeConstants.kGrabDebounceSeconds / 2.0);
        assertTrue(SmartDashboard.getBoolean("Garra/PicoCorriente", false));
        io.setCurrentOverrideAmps(null);
        runFor(kLoopSeconds);
        assertFalse(intake.hasPiece());
    }

    // Sin pieza ni llegada a cerrada en kCloseTimeoutSeconds: vuelve a abrir
    @Test
    public void closeTimeoutReopens() {
        openAndWait();
        // Algo frena la garra pero sin subir la corriente
        io.setPiecePos(kPiecePos);
        io.setCurrentOverrideAmps(0.0);
        assertTrue(intake.requestClose());
        runFor(IntakeConstants.kCloseTimeoutSeconds - 0.1);
        assertEquals(State.CLOSING, intake.getState());
        runFor(0.2);
        assertEquals(State.OPENING, intake.getState());
    }

    // En HOLDING, si la garra se cierra por completo la pieza se salio: vuelve a abrir
    @Test
    public void lostPieceReopens() {
        grabPiece();
        io.setPiecePos(null);
        assertTrue(runUntil(() -> intake.getState() != State.HOLDING, kTravelSeconds));
        assertEquals(State.OPENING, intake.getState());
        assertTrue(io.getPositionRot() <= IntakeConstants.kWorkMaxPos);
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds));
    }

    // El piloto siempre puede abrir, tambien con pieza
    @Test
    public void pilotCanOpenFromHolding() {
        grabPiece();
        assertTrue(intake.requestOpen());
        runFor(kLoopSeconds);
        assertTrue(io.getVolts() < 0.0, "no abrio");
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds));
    }

    // Comer estando ya con pieza no reinicia nada
    @Test
    public void closeWhileHoldingIsIgnored() {
        grabPiece();
        assertFalse(intake.requestClose());
        assertEquals(State.HOLDING, intake.getState());
    }

    // Comandos de un toque y del manual
    @Test
    public void commandsRequestStates() {
        CommandScheduler.getInstance().schedule(intake.openCommand());
        runFor(kLoopSeconds);
        assertEquals(State.OPENING, intake.getState());
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds));
        CommandScheduler.getInstance().schedule(intake.closeCommand());
        runFor(kLoopSeconds);
        assertEquals(State.CLOSING, intake.getState());
    }

    // --- Limites (funcion estatica) ---

    @Test
    public void limitVoltsRespectsWorkRangeInNormalMode() {
        double v = IntakeConstants.kMoveMaxVolts;
        double mid = (IntakeConstants.kWorkMinPos + IntakeConstants.kWorkMaxPos) / 2.0;
        // Dentro del rango: los dos sentidos
        assertEquals(v, IntakeSubsystem.limitVolts(v, mid, false), kEpsilon);
        assertEquals(-v, IntakeSubsystem.limitVolts(-v, mid, false), kEpsilon);
        // En el minimo de trabajo y debajo (desde 0): solo cerrar
        for (double pos : new double[] {IntakeConstants.kWorkMinPos, 0.0, IntakeConstants.kAbsMinPos}) {
            assertEquals(0.0, IntakeSubsystem.limitVolts(-v, pos, false), kEpsilon);
            assertEquals(v, IntakeSubsystem.limitVolts(v, pos, false), kEpsilon);
        }
        // En el maximo de trabajo y arriba: solo abrir
        for (double pos : new double[] {IntakeConstants.kWorkMaxPos, IntakeConstants.kAbsMaxPos}) {
            assertEquals(0.0, IntakeSubsystem.limitVolts(v, pos, false), kEpsilon);
            assertEquals(-v, IntakeSubsystem.limitVolts(-v, pos, false), kEpsilon);
        }
    }

    @Test
    public void limitVoltsRespectsAbsoluteRangeInCalibration() {
        double v = IntakeConstants.kManualVolts;
        // Entre el rango de trabajo y el absoluto: en calibracion si se mueve
        double belowWork = (IntakeConstants.kAbsMinPos + IntakeConstants.kWorkMinPos) / 2.0;
        double aboveWork = (IntakeConstants.kWorkMaxPos + IntakeConstants.kAbsMaxPos) / 2.0;
        assertEquals(-v, IntakeSubsystem.limitVolts(-v, belowWork, true), kEpsilon);
        // Arriba del rango de trabajo queda cerca del tope: se mueve, pero ya frenando
        double nearTop = IntakeSubsystem.limitVolts(v, aboveWork, true);
        assertTrue(nearTop >= IntakeConstants.kLimitCreepVolts && nearTop <= v, "cerca del tope: " + nearTop);
        assertEquals(0.0, IntakeSubsystem.limitVolts(-v, IntakeConstants.kAbsMinPos, true), kEpsilon);
        assertEquals(v, IntakeSubsystem.limitVolts(v, IntakeConstants.kAbsMinPos, true), kEpsilon);
        assertEquals(0.0, IntakeSubsystem.limitVolts(v, IntakeConstants.kAbsMaxPos, true), kEpsilon);
        assertEquals(-v, IntakeSubsystem.limitVolts(-v, IntakeConstants.kAbsMaxPos, true), kEpsilon);
    }

    // Tope de voltaje y entradas invalidas
    @Test
    public void limitVoltsCapsAndRejectsInvalidInput() {
        double mid = (IntakeConstants.kWorkMinPos + IntakeConstants.kWorkMaxPos) / 2.0;
        assertEquals(IntakeConstants.kMaxVolts, IntakeSubsystem.limitVolts(12.0, mid, false), kEpsilon);
        assertEquals(-IntakeConstants.kMaxVolts, IntakeSubsystem.limitVolts(-12.0, mid, true), kEpsilon);
        assertEquals(0.0, IntakeSubsystem.limitVolts(Double.NaN, mid, false), kEpsilon);
        assertEquals(0.0, IntakeSubsystem.limitVolts(1.0, Double.NaN, false), kEpsilon);
        assertEquals(0.0, IntakeSubsystem.limitVolts(-1.0, Double.NaN, true), kEpsilon);
    }

    // En operacion normal, abrir desde 0 primero entra al rango de trabajo (cerrando)
    @Test
    public void openFromZeroMovesIntoWorkRange() {
        assertEquals(0.0, io.getPositionRot(), kEpsilon);
        assertTrue(intake.requestOpen());
        runFor(kLoopSeconds);
        assertTrue(io.getVolts() > 0.0);
        assertTrue(runUntil(() -> intake.getState() == State.OPEN, kTravelSeconds));
    }

    // --- Calibracion ---

    // Manual con limites absolutos: cierra hasta kAbsMaxPos y abre hasta kAbsMinPos
    @Test
    public void calibrationManualRespectsAbsoluteLimits() {
        createIntake(true);
        assertFalse(intake.requestOpen());
        assertFalse(intake.requestClose());
        intake.setManual(1.0);
        runFor(kLoopSeconds);
        assertEquals(State.MANUAL, intake.getState());
        assertEquals(IntakeConstants.kManualVolts, io.getVolts(), kEpsilon);
        for (int i = 0; i < 1000 && io.getPositionRot() < IntakeConstants.kAbsMaxPos; i++) {
            intake.setManual(1.0);
            runFor(kLoopSeconds);
        }
        // Pasa el rango de trabajo y se detiene en el absoluto
        assertTrue(io.getPositionRot() > IntakeConstants.kWorkMaxPos);
        intake.setManual(1.0);
        runFor(kLoopSeconds);
        assertEquals(0.0, intake.getAppliedVolts(), kEpsilon);
        assertTrue(io.getPositionRot() <= IntakeConstants.kAbsMaxPos + kManualStepRot);
        for (int i = 0; i < 1000 && io.getPositionRot() > IntakeConstants.kAbsMinPos; i++) {
            intake.setManual(-1.0);
            runFor(kLoopSeconds);
        }
        intake.setManual(-1.0);
        runFor(kLoopSeconds);
        assertEquals(0.0, intake.getAppliedVolts(), kEpsilon);
        intake.releaseManual();
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
    }

    // En calibracion no hay deteccion de pieza ni auto-agarre
    @Test
    public void calibrationHasNoPieceDetection() {
        createIntake(true);
        io.setPiecePos(kPiecePos);
        assertFalse(intake.requestClose());
        runFor(0.5);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
        for (int i = 0; i < 200; i++) {
            intake.setManual(1.0);
            runFor(kLoopSeconds);
        }
        assertEquals(kPiecePos, io.getPositionRot(), kEpsilon);
        assertTrue(io.getStatorCurrentAmps() >= IntakeConstants.kGrabCurrentAmps);
        assertEquals(State.MANUAL, intake.getState());
        assertFalse(intake.hasPiece());
    }

    // Fuera de calibracion el manual no hace nada
    @Test
    public void manualIgnoredOutsideCalibration() {
        intake.setManual(1.0);
        runFor(0.2);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
    }

    // El comando manual aplica mientras corre y al terminar deja neutro
    @Test
    public void calibrationManualCommandStopsOnRelease() {
        createIntake(true);
        Command manual = intake.manualCommand(1.0);
        CommandScheduler.getInstance().schedule(manual);
        runFor(0.2);
        assertEquals(State.MANUAL, intake.getState());
        assertEquals(IntakeConstants.kManualVolts, io.getVolts(), kEpsilon);
        manual.cancel();
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
    }

    // --- Deshabilitado ---

    // HOLDING se conserva al deshabilitar (motor en neutro) y sigue apretando al re-habilitar
    @Test
    public void holdingSurvivesDisableAndReenable() {
        grabPiece();
        setEnabled(false);
        runFor(0.2);
        assertEquals(State.HOLDING, intake.getState());
        assertTrue(io.isNeutral());
        setEnabled(true);
        runFor(kLoopSeconds);
        assertEquals(State.HOLDING, intake.getState());
        assertEquals(IntakeConstants.kHoldVolts, io.getVolts(), kEpsilon);
    }

    // Cualquier otro estado vuelve a NEUTRAL al deshabilitar, y no se mueve al re-habilitar
    @Test
    public void otherStatesReturnToNeutralWhenDisabled() {
        openAndWait();
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        setEnabled(true);
        assertTrue(intake.requestClose());
        runFor(kLoopSeconds);
        assertEquals(State.CLOSING, intake.getState());
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(io.isNeutral());
        assertFalse(intake.requestOpen());
        assertFalse(intake.requestClose());
        double pos = io.getPositionRot();
        setEnabled(true);
        runFor(0.5);
        assertEquals(State.NEUTRAL, intake.getState());
        assertEquals(pos, io.getPositionRot(), kEpsilon);
    }

    // --- Fallas ---

    @Test
    public void overTemperatureFaultsUntilDisabled() {
        openAndWait();
        assertTrue(intake.requestClose());
        runFor(kLoopSeconds);
        io.setTempCelsius(IntakeConstants.kMaxTempCelsius);
        runFor(kLoopSeconds);
        assertEquals(State.FAULT, intake.getState());
        assertTrue(io.isNeutral());
        // Enclavada: ni abrir se acepta, aunque la temperatura baje
        io.setTempCelsius(25.0);
        assertFalse(intake.requestOpen());
        runFor(0.5);
        assertEquals(State.FAULT, intake.getState());
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        setEnabled(true);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
        assertTrue(intake.requestOpen());
    }

    @Test
    public void motorNotOkFaults() {
        grabPiece();
        io.setOk(false);
        runFor(kLoopSeconds);
        assertEquals(State.FAULT, intake.getState());
        assertTrue(io.isNeutral());
        assertFalse(intake.hasPiece());
        assertFalse(SmartDashboard.getBoolean("Garra/MotorOK", true));
        io.setOk(true);
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, intake.getState());
    }

    // El manual de calibracion tambien cae en FAULT
    @Test
    public void calibrationOverTemperatureFaults() {
        createIntake(true);
        io.setTempCelsius(IntakeConstants.kMaxTempCelsius + 5.0);
        intake.setManual(1.0);
        runFor(kLoopSeconds);
        assertEquals(State.FAULT, intake.getState());
        assertTrue(io.isNeutral());
    }

    // --- PonerCero ---

    @Test
    public void zeroButtonOnlyWorksWhenDisabled() {
        assertFalse(SmartDashboard.getBoolean("Garra/PonerCero", true));
        io.setPositionRot(40.0);
        // Habilitado: se ignora y regresa a false
        SmartDashboard.putBoolean("Garra/PonerCero", true);
        runFor(kLoopSeconds);
        assertEquals(0, io.getZeroCount());
        assertEquals(40.0, io.getPositionRot(), kEpsilon);
        assertFalse(SmartDashboard.getBoolean("Garra/PonerCero", true));
        // Deshabilitado: pone el cero y regresa a false
        setEnabled(false);
        SmartDashboard.putBoolean("Garra/PonerCero", true);
        runFor(kLoopSeconds);
        assertEquals(1, io.getZeroCount());
        assertEquals(0.0, io.getPositionRot(), kEpsilon);
        assertEquals(0.0, intake.getPositionRot(), kEpsilon);
        assertFalse(SmartDashboard.getBoolean("Garra/PonerCero", true));
    }

    // Si algo traba la apertura, deja de empujar a los kOpenTimeoutSeconds y queda en neutro
    @Test
    public void openTimeoutStopsPushing() {
        io.setPositionRot(IntakeConstants.kClosedPos - 5.0);
        // Una "pieza" en la posicion actual no estorba al abrir; se traba forzando la corriente
        // y congelando la posicion cada ciclo
        double stuck = io.getPositionRot();
        assertTrue(intake.requestOpen());
        int cycles = (int) Math.round((IntakeConstants.kOpenTimeoutSeconds + 0.2) / 0.02);
        for (int i = 0; i < cycles; i++) {
            io.setPositionRot(stuck);
            SimHooks.stepTiming(0.02);
            CommandScheduler.getInstance().run();
        }
        assertEquals(State.NEUTRAL, intake.getState());
        assertEquals(0.0, intake.getAppliedVolts(), 1e-9);
    }

    // Cerca de un limite el voltaje hacia ese limite baja en rampa; alejandose no se toca
    @Test
    public void voltsRampDownNearLimits() {
        double zone = IntakeConstants.kLimitSlowZonePos;
        double creep = IntakeConstants.kLimitCreepVolts;
        double manual = IntakeConstants.kManualVolts;
        double min = IntakeConstants.kAbsMinPos;
        double max = IntakeConstants.kAbsMaxPos;
        // Lejos del limite: pasa completo
        assertEquals(-manual, IntakeSubsystem.limitVolts(-manual, min + zone * 1.5, true), 1e-9);
        // A media zona: a la mitad entre el pedido y el minimo
        assertEquals(-(creep + (manual - creep) * 0.5),
                IntakeSubsystem.limitVolts(-manual, min + zone * 0.5, true), 1e-9);
        // Casi en el limite: solo el voltaje minimo
        assertEquals(-creep, IntakeSubsystem.limitVolts(-manual, min + 1e-9, true), 1e-6);
        // En el limite o pasado: cero
        assertEquals(0.0, IntakeSubsystem.limitVolts(-manual, min, true), 1e-9);
        assertEquals(0.0, IntakeSubsystem.limitVolts(-manual, min - 0.2, true), 1e-9);
        // Alejandose del limite no se reduce
        assertEquals(manual, IntakeSubsystem.limitVolts(manual, min + zone * 0.1, true), 1e-9);
        // Lo mismo del lado de cerrar
        assertEquals(creep + (manual - creep) * 0.5,
                IntakeSubsystem.limitVolts(manual, max - zone * 0.5, true), 1e-9);
        assertEquals(0.0, IntakeSubsystem.limitVolts(manual, max + 0.1, true), 1e-9);
    }
}
