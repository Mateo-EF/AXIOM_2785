// Description: Pruebas de sanidad de las constantes.
// Authors: LamBot 3478
// Notes: Chasis (Phoenix 5) y brazo (Phoenix 6) comparten el bus CAN: se exige que ningun ID
//        se repita en todo el robot. El TOF tiene su propio espacio de IDs.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;

import org.junit.jupiter.api.Test;

import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SubsystemFlags;

public class ConstantsTest {

    @Test
    public void canIdsAreUniqueAndInRange() {
        int[] ids = {DriveConstants.kLeftLeaderId, DriveConstants.kLeftFollowerId,
            DriveConstants.kRightLeaderId, DriveConstants.kRightFollowerId};
        Set<Integer> seen = new HashSet<>();
        for (int id : ids) {
            assertTrue(id >= 0 && id <= 62, "ID fuera de rango: " + id);
            seen.add(id);
        }
        assertEquals(ids.length, seen.size(), "hay IDs duplicados");
    }

    // Ningun ID CAN se repite entre chasis, brazo (motores y CANcoder) y garra
    @Test
    public void allRobotCanIdsAreUniqueAndInRange() {
        int[] ids = {DriveConstants.kLeftLeaderId, DriveConstants.kLeftFollowerId,
            DriveConstants.kRightLeaderId, DriveConstants.kRightFollowerId,
            ArmConstants.kLeaderMotorId, ArmConstants.kFollowerMotorId, ArmConstants.kEncoderId,
            IntakeConstants.kMotorId};
        Set<Integer> seen = new HashSet<>();
        for (int id : ids) {
            assertTrue(id >= 0 && id <= 62, "ID fuera de rango: " + id);
            assertTrue(seen.add(id), "ID CAN repetido en el robot: " + id);
        }
        assertTrue(ArmConstants.kTofId >= 0 && ArmConstants.kTofId <= 62, "ID del TOF fuera de rango");
    }

    @Test
    public void armConstantsHaveNoBlockingErrors() {
        assertTrue(ArmConstants.blockingErrors().isEmpty(), ArmConstants.blockingErrors().toString());
        int warnings = (ArmConstants.kCanIdsConfirmed ? 0 : 1) + (ArmConstants.kCalibration ? 1 : 0);
        assertEquals(warnings, ArmConstants.validate().size());
    }

    @Test
    public void armReductionIsPositive() {
        assertTrue(ArmConstants.kMotorToArmReduction > 0.0);
    }

    // Niveles en orden ascendente y dentro del rango permitido
    @Test
    public void armLevelsAreOrderedAndWithinLimits() {
        double[] levels = {ArmConstants.kPositionFloorDeg, ArmConstants.kPositionMidDeg,
            ArmConstants.kPositionUpDeg};
        for (int i = 0; i < levels.length; i++) {
            assertTrue(levels[i] >= ArmConstants.kMinAngleDeg && levels[i] <= ArmConstants.kMaxAngleDeg,
                    "nivel fuera de limites: " + levels[i]);
            if (i > 0) {
                assertTrue(levels[i] > levels[i - 1], "niveles fuera de orden");
            }
        }
        assertTrue(ArmConstants.kMinAngleDeg < ArmConstants.kMaxAngleDeg);
        // El piso debe contar como "en 0" (ahi termina el descenso tras un atasco)
        assertTrue(Math.abs(ArmConstants.kPositionFloorDeg) <= ArmConstants.kAtZeroToleranceDeg);
    }

    // Topes de voltaje coherentes: manual y falla por debajo del tope general
    @Test
    public void armVoltageLimitsAreSafe() {
        assertTrue(ArmConstants.kMaxVolts > 0.0 && ArmConstants.kMaxVolts <= 12.0);
        assertTrue(ArmConstants.kManualMaxVolts > 0.0
                && ArmConstants.kManualMaxVolts + ArmConstants.kG <= ArmConstants.kMaxVolts);
        assertTrue(ArmConstants.kFaultMaxVolts > 0.0
                && ArmConstants.kFaultMaxVolts <= ArmConstants.kMaxVolts);
        assertTrue(ArmConstants.kJamCurrentAmps <= ArmConstants.kStatorCurrentLimitAmps,
                "el atasco nunca se detectaria con la corriente topada");
        assertTrue(ArmConstants.kFaultDescendDegPerSec > 0.0
                && ArmConstants.kFaultDescendDegPerSec < ArmConstants.kMaxVelDegPerSec);
        assertTrue(ArmConstants.kTofDetectMm > 0.0);
    }

    // Los botones del brazo no chocan entre si ni con el modo lento
    @Test
    public void armButtonsDoNotCollide() {
        int[] buttons = {OperatorConstants.kSlowModeButton, OperatorConstants.kArmManualButton,
            OperatorConstants.kArmFloorButton, OperatorConstants.kArmMidButton,
            OperatorConstants.kArmUpButton};
        Set<Integer> seen = new HashSet<>();
        for (int button : buttons) {
            assertTrue(seen.add(button), "boton repetido: " + button);
        }
    }

    // La bandera apagada, la simulacion o un ID invalido impiden tocar el hardware real
    @Test
    public void realHardwareNeedsFlagNoSimAndValidIds() {
        assertTrue(RobotContainer.usesRealHardware(true, false, false));
        assertFalse(RobotContainer.usesRealHardware(false, false, false));
        assertFalse(RobotContainer.usesRealHardware(true, true, false));
        assertFalse(RobotContainer.usesRealHardware(true, false, true));
    }

    // Cada bandera apagada genera exactamente un aviso
    @Test
    public void disabledSubsystemFlagsAreReported() {
        int disabled = (SubsystemFlags.kDriveEnabled ? 0 : 1) + (SubsystemFlags.kArmEnabled ? 0 : 1)
                + (SubsystemFlags.kIntakeEnabled ? 0 : 1);
        assertEquals(disabled, SubsystemFlags.validate().size());
    }

    // --- Garra ---

    @Test
    public void intakeConstantsHaveNoBlockingErrors() {
        assertTrue(IntakeConstants.blockingErrors().isEmpty(), IntakeConstants.blockingErrors().toString());
        int warnings = (IntakeConstants.kCanIdConfirmed ? 0 : 1) + (IntakeConstants.kCalibration ? 1 : 0);
        assertEquals(warnings, IntakeConstants.validate().size());
    }

    // El TalonFX de la garra no comparte ID con los TalonFX del brazo
    @Test
    public void intakeMotorIdIsValidAndDifferentFromArm() {
        assertTrue(IntakeConstants.kMotorId >= 0 && IntakeConstants.kMotorId <= 62);
        assertTrue(IntakeConstants.kMotorId != ArmConstants.kLeaderMotorId);
        assertTrue(IntakeConstants.kMotorId != ArmConstants.kFollowerMotorId);
    }

    // kAbsMin <= kWorkMin <= kOpenPos < kClosedPos <= kWorkMax <= kAbsMax
    @Test
    public void intakeRangesAreOrdered() {
        assertTrue(IntakeConstants.rangesAreOrdered());
        assertTrue(IntakeConstants.kAbsMinPos <= IntakeConstants.kWorkMinPos);
        assertTrue(IntakeConstants.kWorkMinPos <= IntakeConstants.kOpenPos);
        assertTrue(IntakeConstants.kOpenPos < IntakeConstants.kClosedPos);
        assertTrue(IntakeConstants.kClosedPos <= IntakeConstants.kWorkMaxPos);
        assertTrue(IntakeConstants.kWorkMaxPos <= IntakeConstants.kAbsMaxPos);
        // El cero (posicion inicial) queda dentro del rango absoluto
        assertTrue(IntakeConstants.kAbsMinPos <= 0.0 && 0.0 <= IntakeConstants.kAbsMaxPos);
        assertTrue(IntakeConstants.kPosTolerance > 0.0
                && IntakeConstants.kPosTolerance < IntakeConstants.kClosedPos - IntakeConstants.kOpenPos);
    }

    // Voltajes y corrientes coherentes: todo por debajo del tope; la pieza se puede detectar
    @Test
    public void intakeVoltageAndCurrentLimitsAreSafe() {
        assertTrue(IntakeConstants.kMaxVolts > 0.0 && IntakeConstants.kMaxVolts <= 12.0);
        assertTrue(IntakeConstants.kMoveMaxVolts > 0.0 && IntakeConstants.kMoveMaxVolts <= IntakeConstants.kMaxVolts);
        assertTrue(IntakeConstants.kHoldVolts > 0.0 && IntakeConstants.kHoldVolts <= IntakeConstants.kMaxVolts);
        assertTrue(IntakeConstants.kManualVolts > 0.0 && IntakeConstants.kManualVolts <= IntakeConstants.kMaxVolts);
        assertTrue(IntakeConstants.kGrabCurrentAmps > 0.0
                && IntakeConstants.kGrabCurrentAmps <= IntakeConstants.kStatorCurrentLimitAmps,
                "la pieza nunca se detectaria con la corriente topada");
        assertTrue(IntakeConstants.kGrabIgnoreSeconds < IntakeConstants.kCloseTimeoutSeconds);
        assertTrue(IntakeConstants.kMaxTempCelsius > 0.0);
        assertTrue(OperatorConstants.kTriggerThreshold > 0.0 && OperatorConstants.kTriggerThreshold < 1.0);
    }
}
