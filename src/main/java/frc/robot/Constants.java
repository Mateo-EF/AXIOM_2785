// Description: Todas las constantes del robot en un solo lugar.
// Authors: LamBot 3478
// Notes: Etiquetas: [DECIDIDO] lo fijo el mentor, [PROVISIONAL] confirmar en el robot,
//        [SUGERIDO] valor inicial ajustable.

package frc.robot;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

import edu.wpi.first.wpilibj.XboxController;

public final class Constants {

    private Constants() {}

    // Interruptores por subsistema: false = ese mecanismo no usa su hardware real (corre con
    // una IO falsa y sus motores no se mueven). Sirve para probar un mecanismo a la vez o
    // cuando otro no esta armado/cableado. Los botones siguen existiendo, pero no hacen nada
    public static final class SubsystemFlags {

        private SubsystemFlags() {}

        public static final boolean kDriveEnabled = false;   // chasis
        public static final boolean kArmEnabled = true;     // brazo
        // Subsistema nuevo (p. ej. intake): agrega aqui kIntakeEnabled y su aviso en validate()

        // Avisos para el Driver Station: un mecanismo apagado no debe pasar desapercibido
        public static List<String> validate() {
            List<String> problems = new ArrayList<>();
            if (!kDriveEnabled) {
                problems.add("Chasis apagado por bandera (SubsystemFlags.kDriveEnabled = false)");
            }
            if (!kArmEnabled) {
                problems.add("Brazo apagado por bandera (SubsystemFlags.kArmEnabled = false)");
            }
            return problems;
        }
    }

    public static final class DriveConstants {

        private DriveConstants() {}

        // Tipos de controlador que puede haber en cada posicion del chasis
        public enum ControllerType { TALON_SRX, VICTOR_SPX }

        // Lado izquierdo: lider y seguidor
        public static final ControllerType kLeftLeaderType = ControllerType.TALON_SRX;    // [PROVISIONAL]
        public static final int kLeftLeaderId = 1;                                        // [PROVISIONAL]
        public static final ControllerType kLeftFollowerType = ControllerType.TALON_SRX;  // [PROVISIONAL]
        public static final int kLeftFollowerId = 2;                                      // [PROVISIONAL]

        // Lado derecho: lider y seguidor
        
        public static final ControllerType kRightLeaderType = ControllerType.TALON_SRX;   // [PROVISIONAL]
        public static final int kRightLeaderId = 3;                                       // [PROVISIONAL]
        public static final ControllerType kRightFollowerType = ControllerType.TALON_SRX; // [PROVISIONAL]
        public static final int kRightFollowerId = 4;                                     // [PROVISIONAL]

        // Cambiar a true despues de verificar los IDs en Phoenix Tuner  [PROVISIONAL]
        public static final boolean kCanIdsConfirmed = false;

        // La inversion se aplica SOLO por lado, en DriveIOCTRE con setInverted. Los dos
        // motores de un lado reciben la misma inversion (en una ToughBox Mini los dos CIM
        // giran igual). Nadie mas invierte: ni DriveSubsystem ni DifferentialDrive.
        public static final boolean kLeftInverted = false;   // [PROVISIONAL] se mide en bloques
        // El lado derecho esta espejeado respecto al izquierdo
        public static final boolean kRightInverted = true;   // [PROVISIONAL]

        // Freno al soltar el stick: el robot se detiene rapido  [DECIDIDO]
        public static final boolean kBrakeMode = true;

        // Zona muerta del stick: ignora el ruido cuando esta suelto  [SUGERIDO]
        public static final double kDeadband = 0.08;
        // Tope de salida en teleop (0 a 1)  [SUGERIDO]
        public static final double kMaxOutput = 1.0;
        // Multiplicador del modo lento  [SUGERIDO]
        // Con kSquareInputs = true el input se eleva al cuadrado despues: a stick completo
        // la salida lenta es aprox 0.6^2 = 36 %, no 60 %.
        public static final double kSlowModeMultiplier = 0.6;
        // Rampa de avance en unidades/s: 2.0 = de 0 a 1 en 0.5 s  [SUGERIDO]
        public static final double kForwardSlewRatePerSec = 2.0;
        // Rampa de giro en unidades/s  [SUGERIDO]
        public static final double kTurnSlewRatePerSec = 3.0;
        // Elevar al cuadrado el input da mas control fino a baja velocidad  [SUGERIDO]
        public static final boolean kSquareInputs = true;

        // Errores que bloquean el chasis: IDs duplicados o fuera de rango 0..62
        public static List<String> blockingErrors() {
            List<String> errors = new ArrayList<>();
            int[] ids = {kLeftLeaderId, kLeftFollowerId, kRightLeaderId, kRightFollowerId};
            Set<Integer> seen = new HashSet<>();
            for (int id : ids) {
                if (id < 0 || id > 62) {
                    errors.add("ID CAN fuera de rango 0..62: " + id);
                }
                if (!seen.add(id)) {
                    errors.add("ID CAN duplicado: " + id);
                }
            }
            return errors;
        }

        // True si hay errores que impiden usar el chasis real
        public static boolean hasBlockingErrors() {
            return !blockingErrors().isEmpty();
        }

        // Todos los problemas: errores bloqueantes mas avisos (IDs sin confirmar)
        public static List<String> validate() {
            List<String> problems = blockingErrors();
            if (!kCanIdsConfirmed) {
                problems.add("Los IDs CAN no estan confirmados (kCanIdsConfirmed = false)");
            }
            return problems;
        }
    }

    public static final class ArmConstants {

        private ArmConstants() {}

        // Dos Kraken X60 (TalonFX, Phoenix 6): el lider recibe las ordenes y el seguidor lo copia  [PROVISIONAL]
        public static final int kLeaderMotorId = 20;
        public static final int kFollowerMotorId = 21;   // [PROVISIONAL]
        // CANcoder del ThroughBore en el eje del pivote (1:1 con el brazo): fuente de verdad  [PROVISIONAL]
        public static final int kEncoderId = 22;
        // TOF de PlayingWithFusion: sus IDs son aparte, no chocan con TalonFX/CANcoder  [PROVISIONAL]
        public static final int kTofId = 0;
        // "rio" = bus CAN del roboRIO; si va en un CANivore, aqui va su nombre  [PROVISIONAL]
        public static final String kCanBus = "rio";
        // Cambiar a true despues de verificar los IDs en Phoenix Tuner y en el TOF  [PROVISIONAL]
        public static final boolean kCanIdsConfirmed = false;

        // Limit switch magnetico de atras (arriba) al roboRIO: bloquea subir  [PROVISIONAL]
        public static final int kBackSwitchDio = 0;

        // TOF (limite de abajo): detecta el brazo si la lectura es valida y menor a esto  [PROVISIONAL]
        public static final double kTofDetectMm = 400.0;
        // La lectura del TOF parpadea (valida/invalida): el limite se activa al instante, pero
        // solo se suelta si el sensor deja de ver el brazo todo este tiempo seguido  [SUGERIDO]
        public static final double kTofHoldSeconds = 0.3;
        // Tiempo de muestreo del TOF en ms (modo Short)  [SUGERIDO]
        public static final double kTofSampleMs = 25.0;

        // ----- Banderas de sentido: se ajustan al calibrar (ver README) -----
        // Cambiar si con voltaje positivo el brazo BAJA  [PROVISIONAL]
        public static final boolean kLeaderInverted = false;
        // Cambiar si los dos motores PELEAN (corriente alta sin moverse)  [PROVISIONAL]
        public static final boolean kFollowerOpposesLeader = true;
        // Cambiar si al subir el brazo el angulo BAJA  [PROVISIONAL]
        public static final boolean kEncoderInverted = false;
        // True si el DIO lee false al activarse el switch  [PROVISIONAL]
        public static final boolean kSwitchPressedIsLow = true;

        // True mientras se calibra: sin niveles, solo manual y sin kG. Cambiar a false al terminar
        public static final boolean kCalibration = false;
        // True: en calibracion tambien aplican los limites por angulo (kMinAngleDeg/kMaxAngleDeg).
        // Solo ponerla en true cuando kEncoderOffsetDeg y kEncoderInverted ya esten bien; con el
        // offset mal, un limite falso no deja mover el brazo. Fuera de calibracion siempre aplican
        public static final boolean kEncoderLimitsInCalibration = true;
        // Lectura cruda del encoder (grados) con el brazo abajo, donde lo detecta el TOF  [PROVISIONAL]
        public static final double kEncoderOffsetDeg = 107.3144;

        // Reduccion motor -> brazo. Tiene backlash: el rotor solo se usa como referencia  [PROVISIONAL]
        public static final double kMotorToArmReduction = 100.0;

        // Niveles en grados (positivo = subir): A = piso, B = medio, Y = arriba  [PROVISIONAL]
        public static final double kPositionFloorDeg = 0.0;
        public static final double kPositionMidDeg = 45.0;   // [PROVISIONAL]
        public static final double kPositionUpDeg = 100.0;    // [PROVISIONAL]
        // Rango permitido del brazo: nunca debajo del piso ni arriba del maximo  [PROVISIONAL]
        public static final double kMinAngleDeg = 0.0;
        public static final double kMaxAngleDeg = 110.0;

        // Error maximo para decir "en meta"  [SUGERIDO]
        public static final double kToleranceDeg = 1.5;
        // Margen para decir "brazo en 0" (fin del descenso tras un atasco)  [SUGERIDO]
        public static final double kAtZeroToleranceDeg = 2.0;

        // PID en voltios por grado de error  [SUGERIDO]
        public static final double kP = 0.10;
        public static final double kI = 0.0;   // [SUGERIDO]
        public static final double kD = 0.0;   // [SUGERIDO]
        // Feedforward: kG sostiene el peso, kS vence friccion  [SUGERIDO]
        // kG en 0: el brazo se sostiene solo por la friccion de la reduccion. Si se mide, es el
        // promedio de los voltios en que apenas sube y apenas baja; kS, la mitad de la diferencia
        public static final double kG = 0.0;
        public static final double kS = 0.0;     // [SUGERIDO]
        // Voltios por grado/s. Teorico: 12 V / (6000 rpm / 100 * 6 grados/s por rpm) = 0.033  [SUGERIDO]
        public static final double kV = 0.033;
        // Angulo del brazo respecto a la horizontal cuando marca 0 (para el coseno de kG)  [PROVISIONAL]
        public static final double kHorizontalOffsetDeg = 0.0;

        // Perfil trapezoidal: velocidad y aceleracion maximas del brazo  [SUGERIDO]
        public static final double kMaxVelDegPerSec = 135.0;
        public static final double kMaxAccelDegPerSecSq = 270.0;   // [SUGERIDO]
        // Al bajar la gravedad ayuda: perfil mas lento para que no golpee abajo  [SUGERIDO]
        public static final double kMaxVelDownDegPerSec = 60.0;
        public static final double kMaxAccelDownDegPerSecSq = 120.0;   // [SUGERIDO]

        // Tope de voltaje en lazo cerrado y en el TalonFX  [SUGERIDO]
        public static final double kMaxVolts = 8.0;
        // Voltaje a stick completo en manual y zona muerta del stick  [SUGERIDO]
        public static final double kManualMaxVolts = 3.0;
        public static final double kManualDeadband = 0.1;   // [SUGERIDO]

        // Stator: limita torque y calor. Supply: protege bateria y breaker  [SUGERIDO]
        public static final double kStatorCurrentLimitAmps = 40.0;
        public static final double kSupplyCurrentLimitAmps = 30.0;   // [SUGERIDO]

        // Atasco: corriente alta, casi sin moverse, con voltaje pedido, durante kJamSeconds  [SUGERIDO]
        public static final double kJamCurrentAmps = 35.0;
        public static final double kJamMaxVelDegPerSec = 2.0;   // [SUGERIDO]
        public static final double kJamMinVolts = 1.0;          // [SUGERIDO]
        public static final double kJamSeconds = 1.0;           // [SUGERIDO]

        // Bajada tras un atasco: lo mas lento posible y con poco voltaje  [SUGERIDO]
        public static final double kFaultDescendDegPerSec = 5.0;
        public static final double kFaultMaxVolts = 1.5;            // [SUGERIDO]
        // Debe alcanzar para bajar desde el maximo: 95 grados / 5 grados/s = 19 s
        public static final double kFaultDescendTimeoutSec = 25.0;  // [SUGERIDO]

        // Solo simulacion: donde se activan el TOF y el switch, y donde esta el tope fisico
        public static final double kSimTofDetectDeg = 0.5;
        public static final double kSimBackSwitchMarginDeg = 2.0;
        public static final double kSimHardStopMarginDeg = 3.0;

        // Errores que bloquean el brazo: IDs fuera de rango 0..62 o repetidos entre si
        public static List<String> blockingErrors() {
            List<String> errors = new ArrayList<>();
            int[] ids = {kLeaderMotorId, kFollowerMotorId, kEncoderId};
            Set<Integer> seen = new HashSet<>();
            for (int id : ids) {
                if (id < 0 || id > 62) {
                    errors.add("Brazo: ID CAN fuera de rango 0..62: " + id);
                }
                if (!seen.add(id)) {
                    errors.add("Brazo: ID CAN duplicado: " + id);
                }
            }
            if (kTofId < 0 || kTofId > 62) {
                errors.add("Brazo: ID del TOF fuera de rango 0..62: " + kTofId);
            }
            return errors;
        }

        // True si hay errores que impiden usar el brazo real
        public static boolean hasBlockingErrors() {
            return !blockingErrors().isEmpty();
        }

        // Todos los problemas: errores bloqueantes mas avisos (IDs sin confirmar, calibracion)
        public static List<String> validate() {
            List<String> problems = blockingErrors();
            if (!kCanIdsConfirmed) {
                problems.add("Brazo: los IDs CAN no estan confirmados (kCanIdsConfirmed = false)");
            }
            if (kCalibration) {
                problems.add("Brazo: modo calibracion activo (kCalibration = true), sin niveles");
            }
            return problems;
        }
    }

    public static final class OperatorConstants {

        private OperatorConstants() {}

        // Un solo piloto controla todo el robot; no hay control de operador  [DECIDIDO]
        public static final int kDriverControllerPort = 0;    // [DECIDIDO] default, ajustable

        // Boton del modo lento del piloto: bumper izquierdo (LB)  [SUGERIDO]
        public static final int kSlowModeButton = XboxController.Button.kLeftBumper.value;

        // El Xbox lee negativo al empujar el stick hacia adelante  [SUGERIDO]
        public static final boolean kInvertForwardAxis = true;
        // En WPILib el giro positivo es antihorario, y el stick derecho da valor positivo  [SUGERIDO]
        public static final boolean kInvertTurnAxis = true;

        // Brazo: niveles con A = piso, B = medio, Y = arriba  [SUGERIDO]
        public static final int kArmFloorButton = XboxController.Button.kA.value;
        public static final int kArmMidButton = XboxController.Button.kB.value;   // [SUGERIDO]
        public static final int kArmUpButton = XboxController.Button.kY.value;    // [SUGERIDO]
        // Start entra y sale del manual; en manual el stick derecho (Y) mueve el brazo  [SUGERIDO]
        public static final int kArmManualButton = XboxController.Button.kStart.value;
        // El Xbox lee negativo al empujar el stick hacia arriba  [SUGERIDO]
        public static final boolean kInvertArmAxis = true;
    }

    public static final class AutoConstants {

        private AutoConstants() {}

        // Duracion del auto de avanzar  [DECIDIDO]
        public static final double kForwardSeconds = 3.0;
        // Potencia del auto de avanzar (0 a 1)  [DECIDIDO]
        public static final double kForwardPercent = 0.40;
        public static final String kDoNothingName = "No hacer nada";
        public static final String kForwardName = "Avanzar 3 segundos";
    }

    public static final class AllianceConstants {

        private AllianceConstants() {}

        // SOLO pruebas/simulacion: nunca reemplaza al FMS/DriverStation
        public static final String kFallbackChooserKey = "Alianza/Fallback (solo pruebas)";
    }
}