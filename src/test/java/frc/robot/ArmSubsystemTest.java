// Description: Pruebas de reglas, limites y fallas del Brazo.
// Authors: LamBot 3478
// Notes: Usa la IO falsa (ArmIOSim): ningun test crea un TalonFX, CANcoder ni TOF real. Todo
//        sale de ArmConstants para que las pruebas sigan validas cuando se calibre.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.arm.ArmSubsystem.State;

public class ArmSubsystemTest {

    private static final double kEpsilon = 1e-9;
    private static final double kLoopSeconds = 0.02;
    // Lo que el brazo puede avanzar en un ciclo con el manual a fondo (el modelo no tiene inercia)
    private static final double kManualStepDeg =
            (ArmConstants.kManualMaxVolts + ArmConstants.kG) / ArmConstants.kV * kLoopSeconds;
    // Margen para "nunca pasa del maximo" en los niveles (redondeo del perfil y del modelo)
    private static final double kOvershootMarginDeg = 0.05;
    // Tiempo suficiente para que el perfil llegue a cualquier nivel, con margen
    private static final double kTravelSeconds =
            (ArmConstants.kMaxAngleDeg - ArmConstants.kMinAngleDeg) / ArmConstants.kMaxVelDownDegPerSec
                    + ArmConstants.kMaxVelDownDegPerSec / ArmConstants.kMaxAccelDownDegPerSecSq + 1.5;

    private ArmIOSim io;
    private ArmSubsystem arm;

    @BeforeEach
    public void setUp() {
        assertTrue(HAL.initialize(500, 0), "no se pudo inicializar el HAL");
        SimHooks.pauseTiming();
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        io = new ArmIOSim();
        setEnabled(true);
        // Por defecto ya calibrado; cada prueba de calibracion crea el suyo
        createArm(false);
    }

    @AfterEach
    public void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        SimHooks.resumeTiming();
        HAL.shutdown();
    }

    private void createArm(boolean calibration) {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        // Las pruebas de calibracion asumen el modo clasico: sin limites por angulo
        arm = new ArmSubsystem(io, calibration, false);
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

    // Avanza y devuelve el angulo maximo visto
    private double runForTrackingMax(double seconds) {
        double max = io.getAngleDeg();
        int cycles = (int) Math.round(seconds / kLoopSeconds);
        for (int i = 0; i < cycles; i++) {
            SimHooks.stepTiming(kLoopSeconds);
            CommandScheduler.getInstance().run();
            max = Math.max(max, io.getAngleDeg());
        }
        return max;
    }

    // Pone el brazo en un angulo como si el robot se habilitara ahi (deshabilitar refresca el sostener)
    private void placeArmAt(double deg) {
        setEnabled(false);
        io.setAngleDeg(deg);
        // Espera a que el filtro del TOF suelte el limite de abajo
        runFor(ArmConstants.kTofHoldSeconds + 2 * kLoopSeconds);
        setEnabled(true);
        runFor(kLoopSeconds);
    }

    // Lleva el brazo a un nivel y espera a que llegue
    private void goToLevel(State level) {
        assertTrue(arm.requestPosition(level), "nivel " + level + " rechazado");
        runFor(kTravelSeconds);
    }

    // Manual hacia arriba hasta pasar targetDeg, luego suelta
    private void manualUpTo(double targetDeg) {
        for (int i = 0; i < 500 && io.getAngleDeg() < targetDeg; i++) {
            arm.setManual(1.0);
            runFor(kLoopSeconds);
        }
        assertTrue(io.getAngleDeg() >= targetDeg, "el manual no subio el brazo");
    }

    // Voltaje de sostener en un angulo (calibrado)
    private static double holdVolts(double angleDeg) {
        return ArmConstants.kG * Math.cos(Math.toRadians(angleDeg + ArmConstants.kHorizontalOffsetDeg));
    }

    // Provoca un atasco con el manual a fondo (arm ya en un angulo) y espera BREAK
    private void jamWithManualUp() {
        io.setJammed(true);
        arm.setManual(1.0);
        for (int i = 0; i < 200 && arm.getState() != State.BREAK; i++) {
            runFor(kLoopSeconds);
        }
        assertEquals(State.BREAK, arm.getState(), "el atasco no llevo a BREAK");
    }

    // --- Angulo: offset y wrap ---

    @Test
    public void angleFromEncoderSubtractsOffsetAndWraps() {
        assertEquals(0.0, ArmSubsystem.angleFromEncoder(37.0, 37.0), kEpsilon);
        assertEquals(15.0, ArmSubsystem.angleFromEncoder(52.0, 37.0), kEpsilon);
        assertEquals(-10.0, ArmSubsystem.angleFromEncoder(27.0, 37.0), kEpsilon);
        // Cruza el +-180 del CANcoder: sigue dando el angulo corto
        assertEquals(20.0, ArmSubsystem.angleFromEncoder(-170.0, 170.0), kEpsilon);
        assertEquals(-20.0, ArmSubsystem.angleFromEncoder(170.0, -170.0), kEpsilon);
        assertEquals(-2.0, ArmSubsystem.angleFromEncoder(179.0, -179.0), kEpsilon);
        for (double raw = -180.0; raw <= 180.0; raw += 7.5) {
            double a = ArmSubsystem.angleFromEncoder(raw, 123.4);
            assertTrue(a >= -180.0 && a <= 180.0, "fuera de -180..180: " + a);
        }
    }

    // El subsistema usa el offset de Constants: con el brazo en un angulo lee ese angulo
    @Test
    public void subsystemReadsAngleWithConstantsOffset() {
        placeArmAt(ArmConstants.kPositionUpDeg);
        assertEquals(ArmConstants.kPositionUpDeg, arm.getAngleDeg(), 1e-6);
        assertEquals(io.getEncoderAbsoluteDeg(),
                SmartDashboard.getNumber("Brazo/EncoderCrudoDeg", Double.NaN), 1e-6);
    }

    // --- Holgura (backlash) ---

    // Al arrancar, el angulo de los motores se iguala al del encoder aunque el rotor diga otra cosa
    @Test
    public void motorAngleStartsEqualToEncoder() {
        io.setAngleDeg(ArmConstants.kPositionMidDeg);
        io.setMotorBacklashDeg(17.0);
        createArm(false);
        runFor(kLoopSeconds);
        assertEquals(0.0, arm.getBacklashDeg(), 1e-6);
        assertEquals(0.0, SmartDashboard.getNumber("Brazo/HolguraDeg", Double.NaN), 1e-6);
        assertEquals(arm.getAngleDeg(),
                SmartDashboard.getNumber("Brazo/AnguloMotoresDeg", Double.NaN), 1e-6);
    }

    // Si el rotor se separa del encoder, la diferencia se publica como holgura
    @Test
    public void backlashIsPublished() {
        runFor(kLoopSeconds);
        io.setMotorBacklashDeg(3.0);
        runFor(kLoopSeconds);
        assertEquals(3.0, arm.getBacklashDeg(), 1e-6);
        assertEquals(3.0, SmartDashboard.getNumber("Brazo/HolguraDeg", Double.NaN), 1e-6);
    }

    // --- Deshabilitado ---

    @Test
    public void disabledKeepsMotorOffAndIgnoresRequests() {
        setEnabled(false);
        runFor(0.1);
        assertFalse(arm.requestPosition(State.MID));
        assertFalse(arm.requestPosition(State.FLOOR));
        arm.setManual(1.0);
        runFor(0.5);
        assertEquals(State.NEUTRAL, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertEquals(0.0, arm.getAppliedVolts(), kEpsilon);
        assertEquals(0.0, io.getAngleDeg(), kEpsilon);
    }

    // Deshabilitar a media subida apaga el motor en el mismo ciclo
    @Test
    public void disableMidClimbStopsMotor() {
        goToLevel(State.MID);
        arm.requestPosition(State.UP);
        runFor(0.2);
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
    }

    // --- Calibracion ---

    @Test
    public void calibrationBlocksLevelsButAllowsManual() {
        createArm(true);
        runFor(0.1);
        for (State level : new State[] {State.FLOOR, State.MID, State.UP}) {
            assertFalse(arm.requestPosition(level), "calibracion acepto el nivel " + level);
        }
        assertEquals(State.NEUTRAL, arm.getState());
        // NEUTRAL en calibracion: sin lazo, motor en neutro
        assertEquals(0.0, io.getVolts(), kEpsilon);
        arm.setManual(1.0);
        runFor(0.1);
        assertEquals(State.MANUAL, arm.getState());
        // Sin kG en calibracion: a fondo es exactamente kManualMaxVolts
        assertEquals(ArmConstants.kManualMaxVolts, io.getVolts(), kEpsilon);
        assertTrue(io.getAngleDeg() > 0.0);
        assertTrue(SmartDashboard.getBoolean("Brazo/Calibracion", false));
    }

    // En calibracion no hay angulo confiable: el atasco solo apaga el motor
    @Test
    public void calibrationJamStopsMotorWithoutDescending() {
        createArm(true);
        manualUpTo(ArmConstants.kPositionMidDeg);
        double angle = io.getAngleDeg();
        jamWithManualUp();
        io.setJammed(false);
        runFor(1.0);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertEquals(angle, io.getAngleDeg(), kEpsilon);
    }

    // --- Manual: switch de atras, TOF y limites de angulo ---

    @Test
    public void manualRespectsBackSwitch() {
        createArm(true);
        // Lejos del TOF: con los dos limites activos seria BREAK
        placeArmAt(ArmConstants.kPositionUpDeg);
        io.setBackSwitchOverride(true);
        arm.setManual(1.0);
        runFor(0.2);
        assertTrue(io.getVolts() <= 0.0, "subio con el switch de atras activo: " + io.getVolts());
        assertTrue(SmartDashboard.getBoolean("Brazo/SubirBloqueado", false));
        // Bajar si se permite
        arm.setManual(-1.0);
        runFor(kLoopSeconds);
        assertEquals(-ArmConstants.kManualMaxVolts, io.getVolts(), kEpsilon);
    }

    @Test
    public void manualRespectsTof() {
        createArm(true);
        io.setLowerLimitOverride(true);
        arm.setManual(-1.0);
        runFor(0.2);
        assertTrue(io.getVolts() >= 0.0, "bajo con el TOF detectando: " + io.getVolts());
        assertTrue(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", false));
        assertTrue(SmartDashboard.getBoolean("Brazo/BajarBloqueado", false));
        arm.setManual(1.0);
        runFor(kLoopSeconds);
        assertTrue(io.getVolts() > 0.0);
    }

    // El TOF simulado detecta el brazo abajo y deja de verlo al subir
    @Test
    public void tofFollowsArmAndPublishesRange() {
        runFor(kLoopSeconds);
        assertTrue(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", false));
        assertTrue(SmartDashboard.getBoolean("Brazo/TofValido", false));
        assertTrue(SmartDashboard.getBoolean("Brazo/TofConectado", false));
        assertTrue(SmartDashboard.getNumber("Brazo/TofRangoMm", Double.NaN) <= ArmConstants.kTofDetectMm);
        placeArmAt(ArmConstants.kPositionMidDeg);
        assertFalse(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", true));
        assertTrue(SmartDashboard.getNumber("Brazo/TofRangoMm", Double.NaN) > ArmConstants.kTofDetectMm);
    }

    // La lectura del TOF parpadea: el limite se activa al instante y aguanta los huecos cortos;
    // solo se suelta tras kTofHoldSeconds seguidos sin ver el brazo
    @Test
    public void tofFlickerDoesNotReleaseLowerLimit() {
        placeArmAt(ArmConstants.kTofMaxAngleDeg / 2.0);
        assertFalse(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", true));
        io.setLowerLimitOverride(true);
        runFor(kLoopSeconds);
        assertTrue(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", false), "no se activo al instante");
        for (int i = 0; i < 20; i++) {
            io.setLowerLimitOverride(i % 2 == 0 ? Boolean.FALSE : Boolean.TRUE);
            runFor(2 * kLoopSeconds);
            assertTrue(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", false), "parpadeo en ciclo " + i);
        }
        arm.setManual(-1.0);
        runFor(kLoopSeconds);
        assertTrue(io.getVolts() >= 0.0, "bajo con el limite activo: " + io.getVolts());
        io.setLowerLimitOverride(false);
        runFor(ArmConstants.kTofHoldSeconds + 2 * kLoopSeconds);
        assertFalse(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", true), "no se solto");
    }

    // Calibracion con limites por angulo: el encoder bloquea bajar en el minimo y subir en el
    // maximo aunque el TOF y el switch no marquen nada; siguen sin funcionar los niveles
    @Test
    public void calibrationWithEncoderLimitsBlocksAtMinAndMax() {
        CommandScheduler.getInstance().unregisterAllSubsystems();
        arm = new ArmSubsystem(io, true, true);
        io.setLowerLimitOverride(false);
        io.setBackSwitchOverride(false);
        placeArmAt(ArmConstants.kMinAngleDeg);
        assertFalse(arm.requestPosition(State.MID));
        arm.setManual(-1.0);
        runFor(0.2);
        assertTrue(io.getVolts() >= 0.0, "bajo debajo del minimo: " + io.getVolts());
        assertTrue(SmartDashboard.getBoolean("Brazo/BajarBloqueado", false));
        assertTrue(SmartDashboard.getBoolean("Brazo/LimitesPorAngulo", false));
        arm.setManual(1.0);
        runFor(kLoopSeconds);
        assertEquals(ArmConstants.kManualMaxVolts, io.getVolts(), kEpsilon);
        placeArmAt(ArmConstants.kMaxAngleDeg);
        arm.setManual(1.0);
        runFor(0.2);
        assertTrue(io.getVolts() <= 0.0, "subio arriba del maximo: " + io.getVolts());
        assertTrue(SmartDashboard.getBoolean("Brazo/SubirBloqueado", false));
        // Sin TOF pero con limite por angulo: en medio del rango si se puede bajar
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setLowerLimitOverride(null);
        io.setTofConnected(false);
        arm.setManual(-1.0);
        runFor(0.1);
        assertTrue(io.getAngleDeg() < ArmConstants.kPositionMidDeg, "no bajo con limite por angulo");
    }

    // La bajada usa su propio perfil, mas lento que la subida
    @Test
    public void descentIsSlowerThanAscent() {
        placeArmAt(ArmConstants.kPositionFloorDeg);
        assertTrue(arm.requestPosition(State.UP));
        double maxUp = 0.0;
        for (int i = 0; i < (int) Math.round(kTravelSeconds / kLoopSeconds); i++) {
            runFor(kLoopSeconds);
            maxUp = Math.max(maxUp, io.getEncoderVelocityDegPerSec());
        }
        assertEquals(ArmConstants.kPositionUpDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
        assertTrue(arm.requestPosition(State.FLOOR));
        double maxDown = 0.0;
        for (int i = 0; i < (int) Math.round(kTravelSeconds / kLoopSeconds); i++) {
            runFor(kLoopSeconds);
            maxDown = Math.max(maxDown, -io.getEncoderVelocityDegPerSec());
        }
        assertEquals(ArmConstants.kPositionFloorDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
        assertTrue(maxUp > ArmConstants.kMaxVelDownDegPerSec * 1.2, "subida lenta: " + maxUp);
        assertTrue(maxDown <= ArmConstants.kMaxVelDownDegPerSec * 1.15, "bajada rapida: " + maxDown);
    }

    // TOF desconectado en calibracion: no es BREAK, pero no se permite bajar (no hay limite)
    @Test
    public void tofDisconnectedInCalibrationBlocksDown() {
        createArm(true);
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setTofConnected(false);
        arm.setManual(-1.0);
        runFor(0.2);
        assertEquals(State.MANUAL, arm.getState());
        assertTrue(io.getVolts() >= 0.0, "bajo sin TOF en calibracion: " + io.getVolts());
        assertEquals(ArmConstants.kPositionMidDeg, io.getAngleDeg(), 1e-6);
        assertFalse(SmartDashboard.getBoolean("Brazo/TofConectado", true));
        assertTrue(SmartDashboard.getBoolean("Brazo/BajarBloqueado", false));
        // Subir si se permite
        arm.setManual(1.0);
        runFor(kLoopSeconds);
        assertEquals(ArmConstants.kManualMaxVolts, io.getVolts(), kEpsilon);
    }

    // TOF desconectado ya calibrado: el encoder sigue protegiendo; sin BREAK y se puede bajar
    @Test
    public void tofDisconnectedCalibratedStillWorks() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setTofConnected(false);
        arm.setManual(-1.0);
        runFor(0.1);
        assertEquals(State.MANUAL, arm.getState());
        assertTrue(io.getAngleDeg() < ArmConstants.kPositionMidDeg - 1.0, "no bajo sin TOF calibrado");
        assertFalse(SmartDashboard.getBoolean("Brazo/TofConectado", true));
        assertTrue(arm.requestPosition(State.FLOOR));
        runFor(kTravelSeconds);
        assertEquals(ArmConstants.kPositionFloorDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
        // En el minimo ya no permite voltaje negativo
        arm.setManual(-1.0);
        runFor(0.2);
        assertTrue(io.getVolts() >= 0.0, "voltaje negativo en el minimo: " + io.getVolts());
    }

    // Calibrado: en el angulo maximo solo se permite el voltaje de sostener
    @Test
    public void manualStopsAtMaxAngle() {
        placeArmAt(ArmConstants.kMaxAngleDeg);
        arm.setManual(1.0);
        double max = runForTrackingMax(1.0);
        assertTrue(io.getVolts() <= holdVolts(arm.getAngleDeg()) + kEpsilon,
                "paso del voltaje de sostener en el maximo: " + io.getVolts());
        assertTrue(max <= ArmConstants.kMaxAngleDeg + 1e-6, "paso de kMaxAngleDeg: " + max);
        assertFalse(io.isBackSwitchPressed());
    }

    // Calibrado: en el angulo minimo no se permite voltaje negativo
    @Test
    public void manualStopsAtMinAngle() {
        runFor(0.1);
        arm.setManual(-1.0);
        runFor(0.5);
        assertTrue(io.getVolts() >= 0.0, "voltaje negativo en el minimo: " + io.getVolts());
        assertEquals(ArmConstants.kMinAngleDeg, io.getAngleDeg(), kEpsilon);
    }

    // Manual a fondo desde 0: se detiene en el maximo (a lo mas un ciclo de avance encima)
    @Test
    public void manualFullUpStopsNearMaxAngle() {
        arm.setManual(1.0);
        double max = runForTrackingMax(3.0);
        assertTrue(max <= ArmConstants.kMaxAngleDeg + kManualStepDeg,
                "el manual paso del maximo mas de un ciclo: " + max);
        double settled = io.getAngleDeg();
        runFor(1.0);
        assertTrue(io.getAngleDeg() <= settled + 1e-6);
    }

    // El comando manual usa el signo del Xbox: stick arriba = subir
    @Test
    public void manualCommandStickUpRaises() {
        double stickUp = OperatorConstants.kInvertArmAxis ? -1.0 : 1.0;
        Command manual = arm.manualCommand(() -> stickUp);
        assertTrue(manual.getRequirements().contains(arm));
        CommandScheduler.getInstance().schedule(manual);
        runFor(0.1);
        assertEquals(State.MANUAL, arm.getState());
        assertTrue(io.getAngleDeg() > 0.0);
    }

    // Stick al cuadrado (despues de la zona muerta): medio stick da cerca de un cuarto del
    // voltaje, para control fino al calibrar
    @Test
    public void manualStickIsSquared() {
        createArm(true);
        placeArmAt(ArmConstants.kMaxAngleDeg / 2.0);
        double input = MathUtil.applyDeadband(0.5, ArmConstants.kManualDeadband);
        double expectedVolts = input * input * ArmConstants.kManualMaxVolts;
        arm.setManual(0.5);
        runFor(kLoopSeconds);
        assertEquals(expectedVolts, io.getVolts(), kEpsilon);
        arm.setManual(-0.5);
        runFor(kLoopSeconds);
        assertEquals(-expectedVolts, io.getVolts(), kEpsilon);
    }

    // Zona muerta: el stick suelto no mueve el brazo (solo sostiene)
    @Test
    public void manualDeadbandHolds() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        arm.setManual(ArmConstants.kManualDeadband * 0.9);
        runFor(0.5);
        assertEquals(holdVolts(arm.getAngleDeg()), io.getVolts(), 1e-6);
        assertEquals(ArmConstants.kPositionMidDeg, io.getAngleDeg(), 1e-6);
    }

    // Los dos motores giran espejeados (seguidor opuesto) y se publica para verlo en Elastic
    @Test
    public void followerMirrorsLeaderInTelemetry() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        arm.setManual(1.0);
        runFor(3 * kLoopSeconds);
        double leaderRps = SmartDashboard.getNumber("Brazo/VelocidadLiderRps", Double.NaN);
        double followerRps = SmartDashboard.getNumber("Brazo/VelocidadSeguidorRps", Double.NaN);
        double leaderVolts = SmartDashboard.getNumber("Brazo/VoltiosLider", Double.NaN);
        double followerVolts = SmartDashboard.getNumber("Brazo/VoltiosSeguidor", Double.NaN);
        double sign = ArmConstants.kFollowerOpposesLeader ? -1.0 : 1.0;
        assertTrue(leaderRps > 0.0, "el lider no gira al subir: " + leaderRps);
        assertEquals(sign * leaderRps, followerRps, kEpsilon);
        assertTrue(leaderVolts > 0.0);
        assertEquals(sign * leaderVolts, followerVolts, kEpsilon);
    }

    // --- Salir del manual ---

    @Test
    public void releasingManualHoldsAngleInNeutral() {
        double stickUp = OperatorConstants.kInvertArmAxis ? -1.0 : 1.0;
        Command manual = arm.manualCommand(() -> stickUp);
        CommandScheduler.getInstance().schedule(manual);
        for (int i = 0; i < 100 && io.getAngleDeg() < ArmConstants.kPositionUpDeg; i++) {
            runFor(kLoopSeconds);
        }
        manual.cancel();
        assertEquals(State.NEUTRAL, arm.getState());
        // Sostiene el ultimo angulo medido (la IO falsa ya avanzo un ciclo despues de medir)
        double released = arm.getAngleDeg();
        assertTrue(released > ArmConstants.kPositionMidDeg);
        runFor(1.0);
        double settled = io.getAngleDeg();
        runFor(1.0);
        assertEquals(State.NEUTRAL, arm.getState());
        // Sostiene contra la gravedad: no cae ni sube
        assertEquals(released, io.getAngleDeg(), ArmConstants.kToleranceDeg);
        assertEquals(settled, io.getAngleDeg(), 1e-3);
    }

    // --- Niveles ---

    @Test
    public void reachesEachLevelFromFloor() {
        for (State level : new State[] {State.MID, State.UP}) {
            double goal = ArmSubsystem.positionDeg(level);
            goToLevel(level);
            assertEquals(level, arm.getState());
            assertEquals(goal, io.getAngleDeg(), ArmConstants.kToleranceDeg, "no llego al nivel " + level);
            assertTrue(arm.isAtGoal(), "isAtGoal false en el nivel " + level);
            runFor(kLoopSeconds);
            assertTrue(SmartDashboard.getBoolean("Brazo/EnMeta", false), "EnMeta false en " + level);
            assertEquals(goal, SmartDashboard.getNumber("Brazo/MetaDeg", Double.NaN), kEpsilon);
            // Regresa al piso para pedir el siguiente nivel
            goToLevel(State.FLOOR);
            assertEquals(ArmConstants.kPositionFloorDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
            assertTrue(arm.isAtGoal());
        }
    }

    // Nunca pasa del maximo, ni subiendo ni sosteniendo
    @Test
    public void neverExceedsMaxAngle() {
        assertTrue(arm.requestPosition(State.UP));
        double max = runForTrackingMax(kTravelSeconds + 3.0);
        assertTrue(max <= ArmConstants.kMaxAngleDeg + kOvershootMarginDeg, "paso de kMaxAngleDeg: " + max);
        assertTrue(arm.getGoalDeg() <= ArmConstants.kMaxAngleDeg);
        assertFalse(io.isBackSwitchPressed());
    }

    // El perfil respeta la velocidad maxima al subir
    @Test
    public void climbRespectsProfileVelocity() {
        assertTrue(arm.requestPosition(State.UP));
        double prev = io.getAngleDeg();
        double maxSpeed = 0.0;
        for (int i = 0; i < (int) (kTravelSeconds / kLoopSeconds); i++) {
            runFor(kLoopSeconds);
            maxSpeed = Math.max(maxSpeed, (io.getAngleDeg() - prev) / kLoopSeconds);
            prev = io.getAngleDeg();
            assertTrue(Math.abs(io.getVolts()) <= ArmConstants.kMaxVolts + kEpsilon);
        }
        assertTrue(maxSpeed <= ArmConstants.kMaxVelDegPerSec * 1.1, "subio demasiado rapido: " + maxSpeed);
    }

    // Se puede pedir cualquier nivel desde cualquier angulo, sin pasar por el piso
    @Test
    public void acceptsUpperLevelsFromAnyAngle() {
        placeArmAt(ArmConstants.kPositionMidDeg / 2.0);
        assertTrue(arm.requestPosition(State.MID));
        assertTrue(arm.requestPosition(State.UP));
        assertEquals(State.UP, arm.getState());
    }

    // Cambio directo entre niveles, hacia arriba y hacia abajo
    @Test
    public void changesLevelWithoutGoingToFloor() {
        goToLevel(State.MID);
        goToLevel(State.UP);
        goToLevel(State.MID);
        assertEquals(State.MID, arm.getState());
        assertEquals(ArmConstants.kPositionMidDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
    }

    // Solo FLOOR, MID y UP son niveles
    @Test
    public void nonLevelStatesAreRejected() {
        assertFalse(arm.requestPosition(State.NEUTRAL));
        assertFalse(arm.requestPosition(State.MANUAL));
        assertFalse(arm.requestPosition(State.BREAK));
        assertEquals(State.NEUTRAL, arm.getState());
    }

    @Test
    public void floorAcceptedFromAnywhere() {
        double[] starts = {ArmConstants.kMinAngleDeg, ArmConstants.kPositionMidDeg,
            ArmConstants.kPositionUpDeg, ArmConstants.kMaxAngleDeg};
        for (double start : starts) {
            placeArmAt(start);
            assertTrue(arm.requestPosition(State.FLOOR), "FLOOR rechazado desde " + start);
            runFor(kTravelSeconds);
            assertEquals(ArmConstants.kPositionFloorDeg, io.getAngleDeg(), ArmConstants.kToleranceDeg);
            assertTrue(io.getAngleDeg() >= ArmConstants.kMinAngleDeg - kEpsilon);
        }
        // Tambien desde MANUAL y desde un nivel
        goToLevel(State.UP);
        assertTrue(arm.requestPosition(State.FLOOR));
        arm.setManual(0.5);
        assertTrue(arm.requestPosition(State.FLOOR));
        assertEquals(State.FLOOR, arm.getState());
    }

    @Test
    public void positionCommandRequestsAndFinishes() {
        Command cmd = arm.positionCommand(State.MID);
        assertTrue(cmd.getRequirements().contains(arm));
        CommandScheduler.getInstance().schedule(cmd);
        runFor(kLoopSeconds);
        assertFalse(cmd.isScheduled());
        assertEquals(State.MID, arm.getState());
    }

    // --- Atasco ---

    // Exige kJamSeconds sostenidos antes de declarar atasco
    @Test
    public void jamNeedsSustainedTime() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setJammed(true);
        arm.setManual(1.0);
        // Un ciclo para que el voltaje aplicado ya sea alto; despues corre el reloj
        runFor(kLoopSeconds);
        runFor(ArmConstants.kJamSeconds - 2 * kLoopSeconds);
        assertEquals(State.MANUAL, arm.getState());
        assertFalse(arm.isJammed());
        runFor(4 * kLoopSeconds);
        assertEquals(State.BREAK, arm.getState());
        assertTrue(arm.isJammed());
    }

    // Un atasco breve (menos de kJamSeconds) no es falla
    @Test
    public void shortJamIsIgnored() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setJammed(true);
        arm.setManual(1.0);
        runFor(ArmConstants.kJamSeconds / 2);
        io.setJammed(false);
        runFor(kLoopSeconds);
        io.setJammed(true);
        runFor(ArmConstants.kJamSeconds / 2);
        assertEquals(State.MANUAL, arm.getState());
        assertFalse(arm.isJammed());
    }

    // Atasco subiendo a un nivel: BREAK y la meta de nivel se cancela
    @Test
    public void jamDuringClimbCancelsGoal() {
        assertTrue(arm.requestPosition(State.UP));
        runFor(0.5);
        io.setJammed(true);
        for (int i = 0; i < 300 && arm.getState() != State.BREAK; i++) {
            runFor(kLoopSeconds);
        }
        assertEquals(State.BREAK, arm.getState());
        assertTrue(arm.isJammed());
        assertFalse(arm.isAtGoal());
        assertEquals(ArmConstants.kMinAngleDeg, arm.getGoalDeg(), kEpsilon);
        runFor(kLoopSeconds);
        assertTrue(SmartDashboard.getBoolean("Brazo/Atasco", false));
        assertEquals("BREAK", SmartDashboard.getString("Brazo/Estado", ""));
    }

    // Atasco -> BREAK, baja lento y con poco voltaje, termina en neutro y rechaza pedidos
    @Test
    public void jamDescendsSlowlyThenNeutralAndRejects() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        jamWithManualUp();
        io.setJammed(false);
        double start = io.getAngleDeg();
        double prev = start;
        double maxDownSpeed = 0.0;
        boolean descended = false;
        int cycles = (int) Math.round(ArmConstants.kFaultDescendTimeoutSec / kLoopSeconds);
        for (int i = 0; i < cycles; i++) {
            runFor(kLoopSeconds);
            double angle = io.getAngleDeg();
            maxDownSpeed = Math.max(maxDownSpeed, (prev - angle) / kLoopSeconds);
            prev = angle;
            assertTrue(Math.abs(io.getVolts()) <= ArmConstants.kFaultMaxVolts + kEpsilon,
                    "voltaje de bajada mayor a kFaultMaxVolts: " + io.getVolts());
            assertEquals(State.BREAK, arm.getState());
            // Nunca sube durante la bajada de falla
            assertTrue(angle <= start + 1e-6, "subio durante la falla: " + angle);
            if (angle < start - 1.0) {
                descended = true;
            }
        }
        assertTrue(descended, "no bajo tras el atasco");
        assertTrue(maxDownSpeed <= ArmConstants.kFaultDescendDegPerSec * 1.2,
                "bajo demasiado rapido: " + maxDownSpeed);
        // Llego al piso y quedo en neutro
        assertTrue(io.getAngleDeg() <= ArmConstants.kAtZeroToleranceDeg, "no llego a 0: " + io.getAngleDeg());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertEquals(0.0, arm.getAppliedVolts(), kEpsilon);
        // Enclavado: rechaza todo
        assertFalse(arm.requestPosition(State.FLOOR));
        assertFalse(arm.requestPosition(State.MID));
        arm.setManual(1.0);
        runFor(0.5);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
    }

    // Si el brazo sigue atascado la bajada se rinde a los kFaultDescendTimeoutSec y apaga
    @Test
    public void jamDescendTimesOutToNeutral() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        jamWithManualUp();
        double angle = io.getAngleDeg();
        int cycles = (int) Math.round((ArmConstants.kFaultDescendTimeoutSec - 1.0) / kLoopSeconds);
        for (int i = 0; i < cycles; i++) {
            runFor(kLoopSeconds);
            assertTrue(Math.abs(io.getVolts()) <= ArmConstants.kFaultMaxVolts + kEpsilon);
        }
        runFor(1.5);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertEquals(angle, io.getAngleDeg(), kEpsilon);
    }

    // Deshabilitar y volver a habilitar es la unica salida de BREAK
    @Test
    public void disableEnableClearsBreak() {
        placeArmAt(ArmConstants.kPositionMidDeg);
        jamWithManualUp();
        io.setJammed(false);
        runFor(ArmConstants.kFaultDescendTimeoutSec + 1.0);
        assertEquals(State.BREAK, arm.getState());
        setEnabled(false);
        runFor(kLoopSeconds);
        assertEquals(State.NEUTRAL, arm.getState());
        assertFalse(arm.isJammed());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        setEnabled(true);
        runFor(0.5);
        assertEquals(State.NEUTRAL, arm.getState());
        assertTrue(arm.requestPosition(State.MID), "no acepta pedidos tras limpiar BREAK");
    }

    // --- Encoder y limites ---

    @Test
    public void encoderLossGoesToBreakWithMotorOff() {
        assertTrue(arm.requestPosition(State.UP));
        runFor(0.5);
        io.setEncoderConnected(false);
        runFor(kLoopSeconds);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertFalse(SmartDashboard.getBoolean("Brazo/EncoderOK", true));
        double angle = io.getAngleDeg();
        // Enclavado aunque el encoder regrese
        io.setEncoderConnected(true);
        runFor(1.0);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        assertEquals(angle, io.getAngleDeg(), kEpsilon);
        assertFalse(arm.requestPosition(State.FLOOR));
    }

    // Sin encoder no hay bajada controlada: ni siquiera tras un atasco
    @Test
    public void encoderLossDuringFaultDescentStopsMotor() {
        placeArmAt(ArmConstants.kPositionUpDeg);
        jamWithManualUp();
        io.setJammed(false);
        runFor(0.5);
        assertTrue(Math.abs(io.getVolts()) > 0.0);
        io.setEncoderConnected(false);
        runFor(kLoopSeconds);
        assertEquals(0.0, io.getVolts(), kEpsilon);
        runFor(1.0);
        assertEquals(0.0, io.getVolts(), kEpsilon);
    }

    // TOF y switch de atras a la vez es imposible: falla de sensor, BREAK enclavado
    @Test
    public void bothLimitsGoToBreak() {
        placeArmAt(ArmConstants.kTofMaxAngleDeg / 2.0);
        arm.setManual(1.0);
        runFor(kLoopSeconds);
        io.setLowerLimitOverride(true);
        io.setBackSwitchOverride(true);
        runFor(kLoopSeconds);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
        // Se quita la causa y sigue enclavado
        io.setLowerLimitOverride(null);
        io.setBackSwitchOverride(null);
        runFor(1.0);
        assertEquals(State.BREAK, arm.getState());
        assertEquals(0.0, io.getVolts(), kEpsilon);
    }

    // Con el brazo arriba el TOF no puede ver el brazo: si marca (garra o pieza enfrente) se
    // ignora, no bloquea la bajada y junto con el switch de atras no manda a BREAK
    @Test
    public void tofIgnoredWhenArmIsUp() {
        placeArmAt(ArmConstants.kPositionUpDeg);
        io.setLowerLimitOverride(true);
        io.setBackSwitchOverride(true);
        runFor(1.0);
        assertEquals(State.NEUTRAL, arm.getState());
        assertFalse(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOF", true));
        assertTrue(SmartDashboard.getBoolean("Brazo/LimiteAbajoTOFCrudo", false));
        assertTrue(SmartDashboard.getBoolean("Brazo/TofIgnoradoPorAngulo", false));
        arm.setManual(-1.0);
        runFor(2 * kLoopSeconds);
        assertTrue(io.getVolts() < 0.0, "no bajo con el TOF ignorado: " + io.getVolts());
        io.setLowerLimitOverride(null);
        io.setBackSwitchOverride(null);
    }

    @Test
    public void tofPlausibleOnlyNearBottomUnlessAngleLimitsIgnored() {
        assertTrue(ArmSubsystem.isTofPlausible(false, ArmConstants.kTofMaxAngleDeg));
        assertFalse(ArmSubsystem.isTofPlausible(false, ArmConstants.kTofMaxAngleDeg + 1.0));
        assertTrue(ArmSubsystem.isTofPlausible(true, ArmConstants.kPositionUpDeg));
    }

    // --- Limites de voltaje (funcion estatica por la que pasa todo voltaje) ---

    @Test
    public void limitVoltsCapsAndBlocksDirections() {
        double max = ArmConstants.kMaxVolts;
        double hold = holdVolts(ArmConstants.kPositionMidDeg);
        assertEquals(max, ArmSubsystem.limitVolts(100.0, max, hold, false, false), kEpsilon);
        assertEquals(-max, ArmSubsystem.limitVolts(-100.0, max, hold, false, false), kEpsilon);
        assertEquals(1.0, ArmSubsystem.limitVolts(1.0, max, hold, false, false), kEpsilon);
        // Nunca pasa de kMaxVolts aunque se pida un tope mayor
        assertEquals(max, ArmSubsystem.limitVolts(100.0, 12.0, hold, false, false), kEpsilon);
        // Tope de la bajada de falla
        assertEquals(-ArmConstants.kFaultMaxVolts,
                ArmSubsystem.limitVolts(-100.0, ArmConstants.kFaultMaxVolts, hold, false, false), kEpsilon);
        // Subir bloqueado: solo el voltaje de sostener; bajar si
        assertEquals(hold, ArmSubsystem.limitVolts(3.0, max, hold, true, false), kEpsilon);
        assertEquals(-2.0, ArmSubsystem.limitVolts(-2.0, max, hold, true, false), kEpsilon);
        assertEquals(0.0, ArmSubsystem.limitVolts(3.0, max, 0.0, true, false), kEpsilon);
        // Pasado la vertical sostener es negativo: se permite para no irse hacia atras
        assertEquals(-0.5, ArmSubsystem.limitVolts(3.0, max, -0.5, true, false), kEpsilon);
        // Bajar bloqueado: nada negativo
        assertEquals(0.0, ArmSubsystem.limitVolts(-2.0, max, hold, false, true), kEpsilon);
        assertEquals(2.0, ArmSubsystem.limitVolts(2.0, max, hold, false, true), kEpsilon);
        // Los dos bloqueados: a lo mas sostener, nunca negativo
        double both = ArmSubsystem.limitVolts(3.0, max, hold, true, true);
        assertTrue(both >= 0.0 && both <= hold + kEpsilon);
        assertEquals(0.0, ArmSubsystem.limitVolts(-3.0, max, hold, true, true), kEpsilon);
    }

    @Test
    public void blockedDirectionsFollowSensorsAndAngle() {
        double max = ArmConstants.kMaxAngleDeg;
        double min = ArmConstants.kMinAngleDeg;
        double mid = (max + min) / 2.0;
        assertTrue(ArmSubsystem.isUpBlocked(true, true, mid));
        assertTrue(ArmSubsystem.isUpBlocked(true, false, mid));
        assertTrue(ArmSubsystem.isUpBlocked(false, false, max));
        assertFalse(ArmSubsystem.isUpBlocked(false, false, mid));
        // En calibracion el angulo no es confiable: solo cuenta el switch
        assertFalse(ArmSubsystem.isUpBlocked(false, true, max + 10.0));
        // Abajo: TOF siempre bloquea
        assertTrue(ArmSubsystem.isDownBlocked(true, true, true, mid));
        assertTrue(ArmSubsystem.isDownBlocked(true, true, false, mid));
        assertTrue(ArmSubsystem.isDownBlocked(false, true, false, min));
        assertFalse(ArmSubsystem.isDownBlocked(false, true, false, mid));
        assertFalse(ArmSubsystem.isDownBlocked(false, true, true, min - 10.0));
        // TOF desconectado: en calibracion bloquea; calibrado manda el encoder
        assertTrue(ArmSubsystem.isDownBlocked(false, false, true, mid));
        assertFalse(ArmSubsystem.isDownBlocked(false, false, false, mid));
        assertTrue(ArmSubsystem.isDownBlocked(false, false, false, min));
    }

    @Test
    public void positionDegMatchesConstants() {
        assertEquals(ArmConstants.kPositionFloorDeg, ArmSubsystem.positionDeg(State.FLOOR), kEpsilon);
        assertEquals(ArmConstants.kPositionMidDeg, ArmSubsystem.positionDeg(State.MID), kEpsilon);
        assertEquals(ArmConstants.kPositionUpDeg, ArmSubsystem.positionDeg(State.UP), kEpsilon);
        assertTrue(Double.isNaN(ArmSubsystem.positionDeg(State.MANUAL)));
    }

    // --- Dashboard ---

    @Test
    public void dashboardPublishesAllKeys() {
        String[] keys = {"Estado", "Calibracion", "AnguloDeg", "EncoderCrudoDeg", "AnguloMotoresDeg",
            "HolguraDeg", "MetaDeg", "SetpointDeg", "ErrorDeg", "EnMeta", "VelocidadDegPorSeg", "Voltios",
            "CorrienteLider", "CorrienteSeguidor", "VelocidadLiderRps", "VelocidadSeguidorRps",
            "VoltiosLider", "VoltiosSeguidor", "LimiteAbajoTOF", "LimiteAtrasSwitch", "TofRangoMm",
            "TofValido", "TofConectado", "EncoderOK", "Atasco", "SubirBloqueado", "BajarBloqueado",
            "Config/LiderInvertido", "Config/SeguidorOpuesto", "Config/EncoderInvertido",
            "Config/SwitchActivoEnBajo", "Config/OffsetEncoderDeg"};
        placeArmAt(ArmConstants.kPositionMidDeg);
        io.setJammed(true);
        arm.setManual(1.0);
        runFor(2 * kLoopSeconds);
        for (String key : keys) {
            assertTrue(SmartDashboard.containsKey("Brazo/" + key), "falta Brazo/" + key);
        }
        // Valores del ciclo actual, no de otra prueba
        assertEquals("MANUAL", SmartDashboard.getString("Brazo/Estado", ""));
        assertFalse(SmartDashboard.getBoolean("Brazo/Calibracion", true));
        assertEquals(arm.getAngleDeg(), SmartDashboard.getNumber("Brazo/AnguloDeg", Double.NaN), kEpsilon);
        assertEquals(io.getVolts(), SmartDashboard.getNumber("Brazo/Voltios", Double.NaN), kEpsilon);
        assertEquals(io.getStatorCurrentAmps(),
                SmartDashboard.getNumber("Brazo/CorrienteLider", Double.NaN), kEpsilon);
        assertEquals(io.getFollowerStatorCurrentAmps(),
                SmartDashboard.getNumber("Brazo/CorrienteSeguidor", Double.NaN), kEpsilon);
        assertTrue(SmartDashboard.getNumber("Brazo/CorrienteSeguidor", 0.0) > 0.0);
        assertTrue(SmartDashboard.getBoolean("Brazo/EncoderOK", false));
        assertFalse(SmartDashboard.getBoolean("Brazo/EnMeta", true));
    }
}
