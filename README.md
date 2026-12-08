# LamBot 3478 · Tank Challenge Template

Template de robot FRC con chasis tank, brazo y garra (intake). Está hecho para que alumnos nuevos cambien valores, prueben y entiendan qué pasó.

> **Estado:** el código compila y tiene pruebas automáticas. **Nada se ha probado en el robot físico.** Hasta que lo pruebes con supervisión, trata todo como no verificado. Los valores marcados **PROVISIONAL** hay que confirmarlos en el robot.

## 1. Qué es el reto y qué está resuelto

**Resuelto:** el chasis. Manejo arcade, zona muerta, rampas, modo lento, brake y dos autónomos.

**Implementado (sin probar en el robot):** el brazo. Dos Kraken X60 que llevan el brazo a tres niveles (A, B, Y) o a mano (Start + stick derecho). **Arranca en modo calibración** (`kCalibration = true`): solo funciona el manual hasta que termines la calibración. Ver la sección 10.

**Implementado (sin probar en el robot):** la garra (intake). Un Kraken X44 que abre y cierra la garra con los gatillos (RT comer, LT abrir) y detecta la pieza por corriente. **También arranca en modo calibración** (`kCalibration = true`): los gatillos solo mueven la garra a mano. **Su único sensor es el encoder del motor: la garra tiene que estar en su posición inicial cada vez que se prende el robot.** Ver la sección 11.

**Por desarrollar:** `Subsistema1`. Está vacío a propósito. Lo diseñan ustedes cuando se publique el reto.

El chasis tiene 4 motores CIM, 2 por lado, con ToughBox Mini. No tiene encoders ni giroscopio.

## 2. Requisitos de instalación

- WPILib 2026 (incluye Java 17 y Gradle).
- Dependencias ya incluidas en `vendordeps/`:
  - CTRE Phoenix 5 y Phoenix 6. Talon SRX y Victor SPX (chasis) usan Phoenix 5. Los TalonFX y el CANcoder del brazo y el TalonFX de la garra usan Phoenix 6. Phoenix 5 pide tener Phoenix 6 instalado también.
  - PlayingWithFusion (`playingwithfusion2026.json`), para el sensor TOF del brazo.
- Para ver datos: **Elastic** (lee NetworkTables). SmartDashboard o Shuffleboard también sirven.
- Para conducir el robot: Driver Station. **Solo corre en Windows.**
- Phoenix Tuner, para ver los controladores y sus CAN IDs.

## 3. Cambia esto y prueba

Todo vive en `src/main/java/frc/robot/Constants.java`. Cambia un valor, guarda y prueba (simulación primero).

Esta tabla es del chasis, los controles y los autos. Las constantes del brazo están en la sección 10 y las de la garra en la sección 11.

| Qué quieres cambiar | Clase anidada | Constante | Default | Etiqueta |
|---|---|---|---|---|
| Prender o apagar el chasis | `SubsystemFlags` | `kDriveEnabled` | `true` | DECIDIDO (ajustable) |
| Prender o apagar el brazo | `SubsystemFlags` | `kArmEnabled` | `true` | DECIDIDO (ajustable) |
| Prender o apagar la garra | `SubsystemFlags` | `kIntakeEnabled` | `true` | DECIDIDO (ajustable) |
| Tipo de controlador izquierdo principal | `DriveConstants` | `kLeftLeaderType` | `TALON_SRX` | PROVISIONAL |
| Tipo de controlador izquierdo secundario | `DriveConstants` | `kLeftFollowerType` | `TALON_SRX` | PROVISIONAL |
| Tipo de controlador derecho principal | `DriveConstants` | `kRightLeaderType` | `TALON_SRX` | PROVISIONAL |
| Tipo de controlador derecho secundario | `DriveConstants` | `kRightFollowerType` | `TALON_SRX` | PROVISIONAL |
| CAN ID izquierdo principal | `DriveConstants` | `kLeftLeaderId` | `1` | PROVISIONAL |
| CAN ID izquierdo secundario | `DriveConstants` | `kLeftFollowerId` | `2` | PROVISIONAL |
| CAN ID derecho principal | `DriveConstants` | `kRightLeaderId` | `3` | PROVISIONAL |
| CAN ID derecho secundario | `DriveConstants` | `kRightFollowerId` | `4` | PROVISIONAL |
| Confirmar que los IDs ya se verificaron | `DriveConstants` | `kCanIdsConfirmed` | `false` | PROVISIONAL |
| Invertir el lado izquierdo | `DriveConstants` | `kLeftInverted` | `false` | PROVISIONAL |
| Invertir el lado derecho | `DriveConstants` | `kRightInverted` | `true` | PROVISIONAL |
| Brake (frenado eléctrico) | `DriveConstants` | `kBrakeMode` | `true` | DECIDIDO |
| Zona muerta de los sticks | `DriveConstants` | `kDeadband` | `0.08` | SUGERIDO |
| Tope de salida en teleop (0 a 1) | `DriveConstants` | `kMaxOutput` | `1.0` | SUGERIDO |
| Fuerza del modo lento | `DriveConstants` | `kSlowModeMultiplier` | `0.6` | SUGERIDO |
| Rampa de avance (por segundo) | `DriveConstants` | `kForwardSlewRatePerSec` | `2.0` | SUGERIDO |
| Rampa de giro (por segundo) | `DriveConstants` | `kTurnSlewRatePerSec` | `3.0` | SUGERIDO |
| Sticks más finos a baja velocidad | `DriveConstants` | `kSquareInputs` | `true` | SUGERIDO |
| Puerto USB del piloto (único control) | `OperatorConstants` | `kDriverControllerPort` | `0` | DECIDIDO (ajustable) |
| Botón del modo lento | `OperatorConstants` | `kSlowModeButton` | `kLeftBumper` (LB) | SUGERIDO |
| Invertir eje de avance | `OperatorConstants` | `kInvertForwardAxis` | `true` | SUGERIDO |
| Invertir eje de giro | `OperatorConstants` | `kInvertTurnAxis` | `true` | SUGERIDO |
| Botón del brazo al piso | `OperatorConstants` | `kArmFloorButton` | `kA` (A) | SUGERIDO |
| Botón del brazo al nivel medio | `OperatorConstants` | `kArmMidButton` | `kB` (B) | SUGERIDO |
| Botón del brazo arriba | `OperatorConstants` | `kArmUpButton` | `kY` (Y) | SUGERIDO |
| Botón para entrar/salir del manual del brazo | `OperatorConstants` | `kArmManualButton` | `kStart` (Start) | SUGERIDO |
| Invertir eje del stick del brazo | `OperatorConstants` | `kInvertArmAxis` | `true` | SUGERIDO |
| Qué tanto hay que apretar un gatillo (0 a 1) para que cuente | `OperatorConstants` | `kTriggerThreshold` | `0.5` | SUGERIDO |
| Tiempo del auto de avance | `AutoConstants` | `kForwardSeconds` | `3.0` | DECIDIDO |
| Potencia del auto de avance | `AutoConstants` | `kForwardPercent` | `0.40` | DECIDIDO |

Qué significan las etiquetas:

- **DECIDIDO:** lo fijó el mentor.
- **PROVISIONAL:** es un valor de arranque. Confírmalo en el robot.
- **SUGERIDO:** es un valor inicial razonable. Ajústalo.

Notas rápidas:

- La inversión se hace **por lado**. Los dos motores de un lado reciben la misma.
- Con `kSquareInputs = true`, el modo lento a stick completo da 0.6² ≈ **36 %** de salida, no 60 %.
- Si hay IDs repetidos o fuera de 0..62, el chasis real **se bloquea**: el código usa un chasis falso, reporta un error en el Driver Station y `Config/OK` queda en `false`. Corrige los IDs en `Constants.java`.
- Si `kCanIdsConfirmed` es `false`, el código solo avisa en el Driver Station. Ponlo en `true` solo después de verificar los IDs en Phoenix Tuner.
- El brazo y la garra siguen la misma regla con sus propios IDs (ver secciones 10 y 11).
- Los defaults de IDs, tipos e inversiones son provisionales. No son datos medidos del robot.

### Banderas de subsistemas

Hasta arriba de `Constants.java` está `SubsystemFlags`. Hay una bandera por mecanismo:

| Bandera | Default | Qué hace en `false` |
|---|---|---|
| `kDriveEnabled` | `true` | El chasis usa una IO falsa: sus motores no se mueven |
| `kArmEnabled` | `true` | El brazo usa una IO falsa: sus motores no se mueven |
| `kIntakeEnabled` | `true` | La garra usa una IO falsa: su motor no se mueve |

- Sirve para probar **un mecanismo a la vez**. Ejemplo, solo el brazo: `kDriveEnabled = false`, `kArmEnabled = true`, `kIntakeEnabled = false`.
- Con una bandera en `false` sale un aviso en el Driver Station y `Config/OK` queda en `false`. En el dashboard se ve en `Config/ChasisHabilitado`, `Config/BrazoHabilitado` y `Config/GarraHabilitada`.
- Los controles del mecanismo apagado no mueven nada, y lo que ves en el dashboard de ese mecanismo es del mecanismo falso, no del robot.
- Cuando agreguen otro subsistema nuevo, se le agrega su bandera aquí mismo, igual que `kIntakeEnabled`, con su aviso en `validate()`.

## 4. Controles de conducción

**Un solo piloto controla todo el robot** con un único control Xbox (puerto 0). No hay operador.

| Control | Qué hace |
|---|---|
| Stick izquierdo, eje Y (`leftY`) | Avanzar y retroceder |
| Stick derecho, eje X (`rightX`) | Girar (no gira mientras el brazo está en manual) |
| Bumper izquierdo (LB, `kSlowModeButton`) | Modo lento mientras lo mantienes |
| A (`kArmFloorButton`) | Brazo al piso (`kPositionFloorDeg`) |
| B (`kArmMidButton`) | Brazo al nivel medio (`kPositionMidDeg`) |
| Y (`kArmUpButton`) | Brazo arriba (`kPositionUpDeg`) |
| Start (`kArmManualButton`) | Entra al manual del brazo. Apriétalo otra vez para salir. Al salir, el brazo se queda donde está |
| Stick derecho, eje Y (`rightY`), solo en manual | Brazo a mano: stick arriba sube, stick abajo baja |
| Gatillo derecho (RT) | Garra: **comer** (cerrar). En calibración: cierra a mano mientras lo mantienes |
| Gatillo izquierdo (LT) | Garra: **abrir**. En calibración: abre a mano mientras lo mantienes |

Brazo:

- A, B y Y son **un toque = un pedido**. El brazo decide si lo acepta (reglas en la sección 10). Se puede ir de un nivel a otro sin pasar por el piso.
- **Mientras el brazo está en manual, el chasis no gira**: el stick derecho es solo del brazo. El avance con el stick izquierdo sí sigue funcionando.
- **En modo calibración (`kCalibration = true`), A, B y Y no hacen nada.** Solo funciona el manual. Así viene de fábrica.
- Los botones del brazo **solo funcionan en teleoperado**.

Garra:

- Un gatillo cuenta como apretado cuando pasa de `kTriggerThreshold` (0.5, a la mitad).
- Fuera de calibración, RT y LT son **un toque = un pedido**. Con RT la garra cierra y decide sola si agarró pieza o no (sección 11). Con LT abre. **El piloto siempre puede abrir**, también con pieza.
- **En modo calibración (`kCalibration = true`), RT y LT mueven la garra a mano solo mientras los mantienes.** Al soltar, el motor se apaga. No hay detección de pieza. Así viene de fábrica.
- Los gatillos de la garra **solo funcionan en teleoperado**.

Si algo va o gira al revés, diagnostica así:

- **Al avanzar, el robot va hacia atrás o gira al revés *también en el auto*:** el problema es el motor. Ajusta `kLeftInverted` / `kRightInverted` y pruébalo en bloques, incluyendo "Avanzar 3 segundos".
- **Solo falla con el stick (el auto va bien):** el stick lee al revés. Ahí sí toca `kInvertForwardAxis` / `kInvertTurnAxis`. El auto no pasa por esos ejes.
- **Los dos motores de un lado se pelean (uno empuja contra el otro):** **deshabilita YA** y corrige el cableado de ese motor. Ninguna constante lo arregla.

## 5. Selector de autos

Elige el auto en el dashboard, en `Autonomo/Selector`.

| Opción | Qué hace |
|---|---|
| **No hacer nada** (default) | El robot se queda quieto |
| **Avanzar 3 segundos** | Avanza al 40 % de potencia durante 3 s y se detiene |

**Tiempo no es distancia.** Con 3 s al 40 % el robot recorre más o menos según batería, piso y peso. No es una distancia fija. Si no hay selección válida, el robot hace "No hacer nada".

## 6. Alianza

- Si el Driver Station o el FMS informan la alianza, el código usa esa. Siempre.
- Si no hay dato (por ejemplo, en simulación), puedes elegir una alianza de prueba en `Alianza/Fallback (solo pruebas)`. Nunca cambia la alianza oficial.
- Los autos actuales no usan la alianza. Es igual para rojo y azul. Está lista para cuando el reto la necesite.

### Qué verás en el dashboard

Todas estas claves se ven en **Elastic** (o en SmartDashboard/Shuffleboard): el código las publica en NetworkTables.

| Clave | Qué muestra |
|---|---|
| `Autonomo/Selector` | Selector de autónomo |
| `Alianza/Efectiva` | Alianza que usa el código (Azul o Rojo) |
| `Alianza/Fuente` | `DriverStation` o `Prueba (fallback)` |
| `Alianza/Fallback (solo pruebas)` | Selector de alianza de prueba |
| `Drive/DemandaIzquierda` | Salida pedida al lado izquierdo (-1 a 1) |
| `Drive/DemandaDerecha` | Salida pedida al lado derecho (-1 a 1) |
| `Drive/ModoLento` | `true` si el modo lento está activo |
| `Config/OK` | `false` si hay algún problema en el chasis, el brazo o la garra: IDs repetidos o fuera de rango, o rangos de la garra fuera de orden (bloquea ese mecanismo), IDs sin confirmar, brazo o garra en calibración o un subsistema apagado (solo aviso) |
| `Config/ChasisHabilitado` | Valor de `kDriveEnabled` |
| `Config/BrazoHabilitado` | Valor de `kArmEnabled` |
| `Config/GarraHabilitada` | Valor de `kIntakeEnabled` |
| `Brazo/...` | Ver la tabla de la sección 10 |
| `Garra/...` | Ver la tabla de la sección 11 |

## 7. Simulación, build y tests

Corre estos comandos en la raíz del proyecto. En Windows usa `gradlew.bat` en vez de `./gradlew`.

| Comando | Para qué |
|---|---|
| `./gradlew build` | Compilar y correr las pruebas |
| `./gradlew test` | Solo las pruebas automáticas |
| `./gradlew simulateJava` | Simulación de escritorio |
| `./gradlew deploy` | Subir el código al roboRIO (con el robot conectado) |

**La simulación y los tests no validan el robot físico.** No prueban cableado, inversiones ni IDs reales.

Checklist en simulación:

- [ ] Abre `simulateJava` y activa el Driver Station simulado.
- [ ] Revisa que el control del piloto esté en el puerto 0 (es el único).
- [ ] Ve `Drive/DemandaIzquierda` y `Drive/DemandaDerecha` mientras mueves el stick.
- [ ] Elige "No hacer nada" en autónomo: las demandas se quedan en 0.
- [ ] Elige "Avanzar 3 segundos": ves 0.40 en ambos lados durante 3 s y luego 0.
- [ ] Revisa `Alianza/Efectiva` y `Alianza/Fuente`.
- [ ] En teleop, aprieta Start: `Brazo/Estado` pasa a `MANUAL`. Mueve el stick derecho y mira `Brazo/AnguloDeg` y `Brazo/Mecanismo`. Aprieta Start otra vez para salir.
- [ ] Con `kCalibration = true`, A, B y Y no cambian `Brazo/Estado`.
- [ ] Con la garra en calibración, mantén RT: `Garra/Estado` pasa a `MANUAL` y `Garra/PosicionRot` sube. Suelta: se detiene.

## 8. Checklist de primera puesta en marcha

Hazla con el robot **en bloques**, con las ruedas sin tocar el piso. Esta lista es del chasis; el brazo y la garra tienen su propio procedimiento en las secciones 10 y 11.

**Antes de encender**

- [ ] Confirma el modelo real de cada controlador: Talon SRX o Victor SPX por CAN. Otros modelos (Talon FX, Victor SP, Victor 888) necesitan otro código.
- [ ] Confirma los 4 CAN IDs en Phoenix Tuner. Ninguno repetido.
- [ ] Confirma qué motores van en el lado izquierdo y cuáles en el derecho.
- [ ] Revisa batería, breaker, conectores y cables.
- [ ] Conecta el control Xbox del piloto en el puerto 0 (es el único).
- [ ] Despeja el área. Una persona tiene la tarea de deshabilitar el robot.

**Pruebas**

- [ ] Cambia `kCanIdsConfirmed` a `true` cuando los IDs estén verificados.
- [ ] Prueba cada lado a baja potencia. Corrige `kLeftInverted` / `kRightInverted` si hace falta, probando también el auto.
- [ ] Confirma que los dos motores de un lado empujan juntos, no uno contra otro. Si pelean, deshabilita YA y corrige el cableado de ese motor.
- [ ] Prueba avance y giro con el stick.
- [ ] Prueba brake, zona muerta, rampa y modo lento.
- [ ] Prueba el auto "No hacer nada".
- [ ] Prueba "Avanzar 3 segundos" en un espacio despejado y con supervisión. **Nunca la primera vez en el piso cerca de personas.**
- [ ] Confirma que el robot se detiene al terminar, al interrumpir y al deshabilitar.

El brake no es un freno mecánico. No garantiza una parada inmediata.

## 9. Dónde implementar `Subsistema1`

Archivo: `src/main/java/frc/robot/subsystems/Subsistema1.java`. Sigue vacío: es para el reto. Tiene una lista de TODOs numerados. En orden:

1. Define el hardware del mecanismo.
2. Crea `Constants.Subsistema1Constants` con los IDs y valores.
3. Crea una capa IO, igual que `subsystems/drive/`, `subsystems/arm/` o `subsystems/intake/`.
4. Escribe métodos y comandos. Cada comando termina con `finallyDo(stop)`.
5. Agrega su bandera en `SubsystemFlags` (ver sección 3).
6. Pon sus botones en el control del piloto, en `RobotContainer.java`. Usa botones que no estén ocupados (tabla de la sección 4).
7. Prueba el mecanismo sin interferir con el chasis, el brazo ni la garra.

### Mapa del código

```
src/main/java/frc/robot/
  Constants.java            <- aquí cambias valores (SubsystemFlags hasta arriba)
  RobotContainer.java       <- controles, selector de autos, bloqueo por IDs inválidos
  Robot.java
  commands/Autos.java       <- los dos autónomos
  subsystems/Subsistema1.java
  subsystems/drive/         <- chasis (DriveSubsystem + IO real y simulado)
  subsystems/arm/           <- brazo (ArmSubsystem + ArmIO, ArmIOHardware real y ArmIOSim simulado)
  subsystems/intake/        <- garra (IntakeSubsystem + IntakeIO, IntakeIOTalonFX real y IntakeIOSim simulado)
  util/AllianceSelector.java
src/test/java/frc/robot/    <- pruebas automáticas (ArmSubsystemTest e IntakeSubsystemTest prueban la lógica del brazo y la garra)
```

## 10. Brazo

Archivos en `src/main/java/frc/robot/subsystems/arm/`, con la misma capa IO que el chasis:

| Archivo | Qué hace |
|---|---|
| `ArmSubsystem.java` | La lógica: estados, reglas, seguridades y control. Todo voltaje pasa por una sola función de límites |
| `ArmIO.java` | Interfaz: lo que la lógica le puede pedir al hardware |
| `ArmIOHardware.java` | El hardware real: 2 TalonFX y CANcoder (Phoenix 6), el TOF (PlayingWithFusion) y el switch de atrás. Aquí viven límites de corriente, tope de voltaje y brake |
| `ArmIOSim.java` | Brazo falso para simulación y pruebas |

### Qué tiene

- **2 Kraken X60** (TalonFX): líder **ID 20**, seguidor **ID 21**, en el bus `"rio"`. El seguidor copia lo que hace el líder: el código solo le manda voltaje al líder. Si gira opuesto o igual al líder lo decide `kFollowerOpposesLeader`.
- **Reducción:** `kMotorToArmReduction = 100` (el motor da 100 vueltas por cada vuelta del brazo). Es **provisional**.
- **Encoder (fuente de verdad):** WCP ThroughBore con CANcoder (**ID 22**) en el eje final del pivote. Gira 1:1 con el brazo y es absoluto: sabe el ángulo aunque se apague el robot.
- **Límite de abajo (adelante):** sensor **TOF de PlayingWithFusion** (**ID 0**). Los TOF tienen su propio espacio de IDs CAN: no chocan con los TalonFX ni el CANcoder. "Detecta el brazo" = lectura válida y rango ≤ `kTofDetectMm` (400 mm), y solo con el brazo en `kTofMaxAngleDeg` (20°) o menos: más arriba lo que ve no es el brazo y se ignora. Si no ve nada, la lectura sale inválida y cuenta como **no detectado** (eso no es falla).
- **Límite de atrás (arriba):** **limit switch magnético** al roboRIO, en DIO 0.
- Motores en **brake**: en neutro el brazo no cae libre por su peso. El brake no es un freno mecánico.

**Por qué el encoder y no el motor:** la reducción tiene mucho juego (backlash). El ángulo que da el rotor del motor no es el ángulo real del brazo. Por eso el control usa el CANcoder del pivote, y el rotor solo se publica como referencia (`Brazo/AnguloMotoresDeg`). La diferencia entre los dos se ve en `Brazo/HolguraDeg`.

Convenciones: ángulo en grados, **positivo = subir** (hacia atrás). **0 = brazo abajo/adelante**, donde el TOF lo detecta. Voltaje positivo = subir. El ángulo es `lectura cruda del encoder − kEncoderOffsetDeg`, envuelto a -180..180.

### Constantes del brazo (`ArmConstants`)

Las banderas de sentido (`kLeaderInverted`, `kFollowerOpposesLeader`, `kEncoderInverted`, `kSwitchPressedIsLow`) están juntas en un solo bloque de `Constants.java`.

| Qué es | Constante | Default | Etiqueta |
|---|---|---|---|
| CAN ID del Kraken líder | `kLeaderMotorId` | `20` | PROVISIONAL |
| CAN ID del Kraken seguidor | `kFollowerMotorId` | `21` | PROVISIONAL |
| CAN ID del CANcoder | `kEncoderId` | `22` | PROVISIONAL |
| ID del TOF (espacio de IDs propio) | `kTofId` | `0` | PROVISIONAL |
| Bus CAN del brazo | `kCanBus` | `"rio"` | PROVISIONAL |
| Confirmar que los IDs ya se verificaron | `kCanIdsConfirmed` | `false` | PROVISIONAL |
| Puerto DIO del switch de atrás | `kBackSwitchDio` | `0` | PROVISIONAL |
| El switch lee `false` al activarse | `kSwitchPressedIsLow` | `true` | PROVISIONAL |
| Distancia a la que el TOF "ve" el brazo (mm) | `kTofDetectMm` | `400.0` | PROVISIONAL |
| Tiempo de muestreo del TOF (ms) | `kTofSampleMs` | `24.0` | SUGERIDO |
| Invertir el líder (cambiar si con voltaje positivo el brazo **baja**) | `kLeaderInverted` | `false` | PROVISIONAL |
| Seguidor opuesto al líder (cambiar si los motores **pelean**) | `kFollowerOpposesLeader` | `true` | PROVISIONAL |
| Invertir el encoder (cambiar si al subir el ángulo **baja**) | `kEncoderInverted` | `false` | PROVISIONAL |
| Modo calibración (sin niveles, solo manual, sin kG) | `kCalibration` | `true` | Cambiar a `false` al terminar de calibrar |
| Límites por ángulo también en calibración | `kEncoderLimitsInCalibration` | `true` | Solo con el offset del encoder ya medido |
| Tiempo que el límite del TOF aguanta lecturas perdidas (s) | `kTofHoldSeconds` | `0.3` | SUGERIDO |
| Ángulo máximo en el que el TOF cuenta como límite de abajo (°) | `kTofMaxAngleDeg` | `20.0` | SUGERIDO. Más arriba se ignora (`Brazo/TofIgnoradoPorAngulo`) |
| Lectura cruda del encoder con el brazo abajo (offset, °) | `kEncoderOffsetDeg` | `0.0` | PROVISIONAL |
| Reducción motor → brazo | `kMotorToArmReduction` | `100.0` | PROVISIONAL |
| Nivel piso (°) | `kPositionFloorDeg` | `0` | PROVISIONAL |
| Nivel medio (°) | `kPositionMidDeg` | `45` | PROVISIONAL |
| Nivel arriba (°) | `kPositionUpDeg` | `90` | PROVISIONAL |
| Ángulo mínimo y máximo permitidos (°) | `kMinAngleDeg` / `kMaxAngleDeg` | `0` / `95` | PROVISIONAL |
| Error máximo para decir "en meta" (°) | `kToleranceDeg` | `1.5` | SUGERIDO |
| Margen para decir "brazo en 0" (°) | `kAtZeroToleranceDeg` | `2.0` | SUGERIDO |
| PID: kP (V por grado de error) / kI / kD | `kP` / `kI` / `kD` | `0.10` / `0` / `0` | SUGERIDO |
| Feedforward: kG (V para sostener el peso) | `kG` | `0.30` | SUGERIDO |
| Feedforward: kS (V para vencer fricción) | `kS` | `0.0` | SUGERIDO |
| Feedforward: kV (V por °/s) | `kV` | `0.033` | SUGERIDO |
| Ángulo real vs horizontal cuando el brazo marca 0 (°) | `kHorizontalOffsetDeg` | `0.0` | PROVISIONAL |
| Velocidad / aceleración máxima en niveles (°/s, °/s²) | `kMaxVelDegPerSec` / `kMaxAccelDegPerSecSq` | `60` / `120` | SUGERIDO |
| Velocidad y aceleración máximas al bajar | `kMaxVelDownDegPerSec`, `kMaxAccelDownDegPerSecSq` | `60`, `120` | SUGERIDO |
| Tope de voltaje del brazo (código y TalonFX) | `kMaxVolts` | `4.0` | SUGERIDO |
| Voltaje a stick completo en manual | `kManualMaxVolts` | `3.0` | SUGERIDO |
| Zona muerta del stick en manual | `kManualDeadband` | `0.1` | SUGERIDO |
| Límite de corriente (stator / supply, A) | `kStatorCurrentLimitAmps` / `kSupplyCurrentLimitAmps` | `40` / `30` | SUGERIDO |
| Atasco: corriente mínima (A) | `kJamCurrentAmps` | `35` | SUGERIDO |
| Atasco: velocidad máxima para decir "no se mueve" (°/s) | `kJamMaxVelDegPerSec` | `2` | SUGERIDO |
| Atasco: voltaje mínimo pedido (V) | `kJamMinVolts` | `1` | SUGERIDO |
| Atasco: tiempo sostenido (s) | `kJamSeconds` | `1` | SUGERIDO |
| Bajada tras atasco: velocidad (°/s) | `kFaultDescendDegPerSec` | `5` | SUGERIDO |
| Bajada tras atasco: tope de voltaje (V) | `kFaultMaxVolts` | `1.5` | SUGERIDO |
| Bajada tras atasco: tiempo máximo (s) | `kFaultDescendTimeoutSec` | `25` | SUGERIDO |
| Simulación: márgenes del TOF, switch y tope | `kSimTofDetectDeg` / `kSimBackSwitchMarginDeg` / `kSimHardStopMarginDeg` | `0.5` / `2` / `3` | Solo simulación |

**De dónde sale kV:** 12 V divididos entre la velocidad libre del brazo. Un Kraken X60 gira libre a unas 6000 rpm; con 100:1 el brazo daría unas 60 rpm, o sea 360 °/s (1 rpm = 6 °/s). 12 / 360 ≈ **0.033**. Es un valor calculado, no medido.

Reglas de IDs del brazo:

- Si alguno de los IDs de TalonFX o CANcoder (20, 21, 22) está fuera de 0..62 o se repite entre ellos, o si `kTofId` está fuera de 0..62, el brazo **se bloquea** (usa un brazo falso), sale un error en el Driver Station y `Config/OK` queda en `false`.
- Si `kCanIdsConfirmed` es `false` o `kCalibration` es `true`, solo avisa (y `Config/OK` también queda en `false`).

### Estados

| Estado | Qué hace el motor | Cómo sale |
|---|---|---|
| `NEUTRAL` | Calibrado: **sostiene el ángulo donde quedó**. En calibración: motor en neutro con brake, sin control | A/B/Y → nivel (si se acepta). Start → `MANUAL` |
| `FLOOR` | Va a `kPositionFloorDeg` con perfil trapezoidal y se queda sosteniendo | Otro nivel, Start, o falla → `BREAK` |
| `MID` | Igual, a `kPositionMidDeg` | Igual |
| `UP` | Igual, a `kPositionUpDeg` | Igual |
| `MANUAL` | Voltaje = stick al cuadrado × `kManualMaxVolts`, más kG si no está en calibración | Start otra vez → `NEUTRAL`, sosteniendo donde quedó |
| `BREAK` | Falla. Rechaza todo. Tras un atasco (calibrado) baja lento; si no, motor en neutro | **Solo deshabilitando y volviendo a habilitar** |

Palabras que vas a ver:

- **Perfil trapezoidal:** en vez de saltar de golpe a la meta, el brazo acelera, va a velocidad constante y frena. Lo limitan `kMaxVelDegPerSec` y `kMaxAccelDegPerSecSq`.
- **PID:** corrige según el error (meta menos ángulo). **kP** es cuántos voltios pone por cada grado de error. Con `kP = 0.10`, 10° de error dan 1 V.
- **Feedforward:** voltaje que se sabe de antemano que hace falta, sin esperar a que haya error.
- **kG:** el voltaje que sostiene el peso del brazo. Se multiplica por el coseno del ángulo respecto a la horizontal: es máximo con el brazo horizontal y 0 con el brazo vertical.
- **Offset:** la lectura cruda del encoder con el brazo abajo. El código la resta para que el brazo abajo marque 0.
- **Holgura (backlash):** el juego de la reducción. El motor puede girar un poco sin que el brazo se mueva.

### Reglas y seguridades

1. **Modo calibración** (`kCalibration = true`): A, B y Y se rechazan. Solo funciona el manual, sin kG. **En calibración los límites por ángulo solo aplican si `kEncoderLimitsInCalibration = true`** (ponla en `true` hasta tener bien `kEncoderOffsetDeg` y `kEncoderInverted`); con ella en `false`, solo el TOF y el switch de atrás detienen el brazo.
2. Deshabilitado o en `BREAK`: se ignora todo pedido.
3. Los niveles se pueden pedir desde cualquier posición. Toda meta queda dentro de `kMinAngleDeg`..`kMaxAngleDeg`.
4. Todo voltaje pasa por una sola función de límites, en todos los estados:
   - Tope de ±`kMaxVolts` (4 V). El TalonFX tiene el mismo tope por su cuenta.
   - **Bajar bloqueado:** el TOF detecta el brazo, o (calibrado) el ángulo está en `kMinAngleDeg` o menos.
   - **Subir bloqueado:** el switch de atrás está activo, o (calibrado) el ángulo está en `kMaxAngleDeg` o más.
5. **TOF desconectado** (`Brazo/TofConectado` en `false`): no manda a `BREAK`, porque fuera de calibración el encoder sigue protegiendo. Sale un aviso en el Driver Station. **En calibración se bloquea bajar en manual**: sin TOF y sin ángulo calibrado no hay límite de abajo.
6. **Fallas que mandan a `BREAK`:**
   - **Atasco:** el brazo debería estar moviéndose (stick en manual, o lejos de su meta) y además hay corriente ≥ `kJamCurrentAmps`, velocidad < `kJamMaxVelDegPerSec` y voltaje pedido ≥ `kJamMinVolts`, todo junto durante `kJamSeconds`. Calibrado: cancela la meta y **baja lento** (`kFaultDescendDegPerSec`, tope `kFaultMaxVolts`) hasta llegar a 0 o hasta `kFaultDescendTimeoutSec`; luego motor en neutro. En calibración: solo apaga el motor.
   - **Encoder sin lectura:** motor en neutro de inmediato.
   - **TOF y switch de atrás activos a la vez:** es imposible físicamente, así que es un problema de cableado o de sensor. Motor en neutro de inmediato.
7. Deshabilitado = motor en neutro. Al volver a habilitar, el brazo sostiene el ángulo donde está (calibrado).
8. Límites de corriente, tope de voltaje y brake viven **dentro del TalonFX** y siguen activos aunque el código se trabe. Los límites por ángulo, TOF, switch y atasco los aplica el código y **necesitan que el loop siga corriendo**.
9. Si la configuración de algún TalonFX o del CANcoder no se aplica, sale un error en el Driver Station y el brazo **no se mueve hasta reiniciar el código**.

**Cómo salir de `BREAK`:** deshabilita y vuelve a habilitar. Antes, mira la causa: `Brazo/Atasco`, `Brazo/EncoderOK`, `Brazo/LimiteAbajoTOF` y `Brazo/LimiteAtrasSwitch`. Si la causa sigue, el brazo vuelve a `BREAK` en cuanto habilitas. Arregla la causa primero.

### Qué verás en Elastic

Todas las claves del brazo empiezan con `Brazo/`. Las más importantes están en negrita.

| Clave | Qué muestra |
|---|---|
| `Brazo/Estado` | `NEUTRAL`, `FLOOR`, `MID`, `UP`, `MANUAL` o `BREAK` |
| `Brazo/Calibracion` | `true` si está en modo calibración (sin niveles) |
| **`Brazo/AnguloDeg`** | **Ángulo del brazo según el encoder (crudo menos offset). 0 = abajo, positivo = arriba** |
| `Brazo/EncoderCrudoDeg` | Lectura cruda del encoder, sin offset (-180 a 180). De aquí sale `kEncoderOffsetDeg` |
| `Brazo/AnguloMotoresDeg` | Ángulo según el rotor del motor. Arranca igual a `AnguloDeg` al prender. Solo referencia |
| `Brazo/HolguraDeg` | `AnguloMotoresDeg` menos `AnguloDeg`: cuánto juego (backlash) hay |
| **`Brazo/MetaDeg`** | **A dónde quiere llegar: el nivel pedido o el ángulo que está sosteniendo** |
| `Brazo/SetpointDeg` | Dónde va el perfil trapezoidal en este momento, camino a la meta |
| **`Brazo/ErrorDeg`** | **`MetaDeg` menos `AnguloDeg`. Positivo = le falta subir** |
| **`Brazo/EnMeta`** | **`true` si hay un nivel pedido y el error es de `kToleranceDeg` o menos** |
| `Brazo/VelocidadDegPorSeg` | Velocidad del brazo según el encoder (°/s) |
| `Brazo/Voltios` | Voltaje que el código manda al líder, ya con todos los límites |
| `Brazo/VoltiosLider` / `Brazo/VoltiosSeguidor` | Voltaje que de verdad aplica cada motor |
| `Brazo/CorrienteLider` / `Brazo/CorrienteSeguidor` | Corriente de cada motor en A. Si las dos suben y el brazo no se mueve, **los motores pelean** |
| `Brazo/VelocidadLiderRps` / `Brazo/VelocidadSeguidorRps` | Velocidad del rotor de cada motor (vueltas/s). Montados espejeados, deben ser **espejo** (mismo número, signo contrario) |
| `Brazo/LimiteAbajoTOF` | `true` si el TOF detecta el brazo (límite de abajo) |
| `Brazo/TofRangoMm` | Distancia que mide el TOF en mm |
| `Brazo/TofValido` | `true` si la lectura del TOF es válida. Sin nada enfrente sale `false`, y eso es normal |
| `Brazo/TofConectado` | `false` si el TOF no responde |
| `Brazo/LimiteAtrasSwitch` | `true` con el switch magnético de atrás activo |
| `Brazo/EncoderOK` | `false` si el encoder no responde (manda a `BREAK`) |
| `Brazo/Atasco` | `true` si se detectó un atasco. Se borra al deshabilitar |
| `Brazo/SubirBloqueado` | `true` si ahorita no se permite voltaje hacia arriba |
| `Brazo/BajarBloqueado` | `true` si ahorita no se permite voltaje hacia abajo |
| `Brazo/Mecanismo` | Dibujo del brazo (Mechanism2d) |
| `Brazo/Config/LiderInvertido` | Valor de `kLeaderInverted` |
| `Brazo/Config/SeguidorOpuesto` | Valor de `kFollowerOpposesLeader` |
| `Brazo/Config/EncoderInvertido` | Valor de `kEncoderInverted` |
| `Brazo/Config/SwitchActivoEnBajo` | Valor de `kSwitchPressedIsLow` |
| `Brazo/Config/OffsetEncoderDeg` | Valor de `kEncoderOffsetDeg` |

Las claves `Brazo/Config/...` se publican una vez al arrancar. Sirven para confirmar que el robot tiene el código que crees, después de cambiar una bandera y hacer deploy.

### Procedimiento de calibración

El brazo **arranca en modo calibración** (`kCalibration = true`). Sigue los pasos **en orden**. Cambia un solo valor a la vez, haz deploy y anota qué pasó.

**Seguridad, siempre:**

- **Nadie cerca del brazo** mientras el robot está habilitado. Manos fuera de cadenas y engranes.
- La primera prueba, con el brazo **libre de obstáculos** y el robot en bloques.
- Una persona tiene la tarea de **deshabilitar** el robot, con la mano en el botón.
- En calibración **no hay límites por ángulo**: solo el TOF y el switch de atrás detienen el brazo. Mueve el stick poco.

1. **Confirma los IDs.** En Phoenix Tuner revisa: Kraken líder ID 20, seguidor ID 21, CANcoder ID 22, y en qué bus están (`kCanBus`). Revisa que `Brazo/TofConectado` marque `true` (si no, revisa el ID del TOF, `kTofId`, y su cable). Corrige lo que no coincida en `Constants.java` y luego cambia `kCanIdsConfirmed` a `true`.
2. **Sentido del encoder (robot DESHABILITADO).** Mueve el brazo **a mano**, despacio. Con la reducción y el brake puede costar trabajo: no lo fuerces. Al **subir**, `Brazo/AnguloDeg` (y `Brazo/EncoderCrudoDeg`) debe **subir**. Si baja, cambia `kEncoderInverted`.
3. **Límites (robot DESHABILITADO).**
   - Lleva el brazo abajo: `Brazo/LimiteAbajoTOF` debe pasar a `true` y `Brazo/TofRangoMm` debe bajar. Si el brazo ya está abajo y no se activa, mira cuánto marca `Brazo/TofRangoMm` y ajusta `kTofDetectMm` a un poco más que ese valor. Si se activa demasiado pronto, bájalo.
   - Lleva el brazo atrás: `Brazo/LimiteAtrasSwitch` debe pasar a `true`. Si está al revés (`true` sin el imán y `false` con el imán), cambia `kSwitchPressedIsLow`.
4. **Sentido de los motores (robot habilitado, en teleop).** Aprieta **Start** y mueve el stick derecho **poco** hacia arriba.
   - Si el brazo **baja** al pedir subir: deshabilita y cambia `kLeaderInverted`.
   - Si el brazo **no se mueve** y suben `Brazo/CorrienteLider` y `Brazo/CorrienteSeguidor`, o si `Brazo/VelocidadLiderRps` y `Brazo/VelocidadSeguidorRps` no son espejo: **los motores pelean**. **Deshabilita YA** y cambia `kFollowerOpposesLeader`.
   - Con el sentido correcto, confirma que al activarse `LimiteAtrasSwitch` ya no sube y al activarse `LimiteAbajoTOF` ya no baja (`Brazo/SubirBloqueado` / `Brazo/BajarBloqueado` en `true`).
5. **Offset (el 0 del brazo).** Pon el brazo abajo, donde lo detecta el TOF. Lee `Brazo/EncoderCrudoDeg` y escribe ese valor en `kEncoderOffsetDeg`. Haz deploy: con el brazo abajo, `Brazo/AnguloDeg` debe marcar **0** (±1°) y `Brazo/Config/OffsetEncoderDeg` debe mostrar tu valor.
6. **Ángulos reales.** En manual, lleva el brazo a cada nivel real (medio y arriba) y lee `Brazo/AnguloDeg`. Escríbelos en `kPositionMidDeg` y `kPositionUpDeg`. Llévalo también lo más atrás que pueda ir con seguridad y escribe un poco menos de ese ángulo en `kMaxAngleDeg`. Los niveles deben quedar en orden y dentro de `kMinAngleDeg`..`kMaxAngleDeg`. Si puedes, mide también qué ángulo hace el brazo con la horizontal cuando marca 0 y escríbelo en `kHorizontalOffsetDeg` (negativo si apunta debajo de la horizontal).
7. **Sal de calibración y ajusta kG y kP.**
   - Pon `kCalibration = false` y haz deploy. `Brazo/Calibracion` debe marcar `false`. Desde aquí el brazo sostiene su peso, acepta A/B/Y y respeta los límites por ángulo.
   - **kG primero.** Pon `kP` en 0 por un momento. Con el manual sube el brazo cerca de horizontal y sal del manual con Start. Si el brazo cae, sube `kG`. Si sube solo, bájalo. Busca el valor que **lo sostiene sin subir ni caer**.
   - **Luego kP.** Regresa `kP` a 0.10. Pide el nivel medio (B). Sube `kP` poco a poco hasta que **llegue sin oscilar** (`Brazo/EnMeta` en `true`, `Brazo/ErrorDeg` cerca de 0).
   - **kD solo si oscila.** Empieza muy chico. **kI casi nunca.**
   - Prueba un nivel a la vez, **siempre con una mano en el botón de deshabilitar**.

### Preguntas abiertas para el alumno

- **Reducción real:** ¿de verdad es 100:1? Cambia `AnguloMotoresDeg`, `HolguraDeg` y kV.
- **Niveles reales:** ¿cuántos grados son de verdad el nivel medio y arriba?
- **Ángulo vs horizontal:** ¿qué ángulo real hace el brazo con la horizontal cuando marca 0? Es `kHorizontalOffsetDeg`.
- **Bus CAN:** ¿el brazo va en el bus del roboRIO (`"rio"`) o en un CANivore?

## 11. Garra (intake)

> **Nada de la garra se ha probado en el robot físico.** Los valores marcados **PROVISIONAL** son de ejemplo (por ejemplo, los rangos 0..100, 20..80 y las posiciones 25 y 75): hay que medirlos en el robot con el procedimiento de abajo.

Archivos en `src/main/java/frc/robot/subsystems/intake/`, con la misma capa IO que el chasis y el brazo:

| Archivo | Qué hace |
|---|---|
| `IntakeSubsystem.java` | La lógica: estados, detección de pieza, seguridades y control. Todo voltaje pasa por una sola función de límites (`limitVolts`) |
| `IntakeIO.java` | Interfaz: lo que la lógica le puede pedir al hardware |
| `IntakeIOTalonFX.java` | El hardware real: 1 TalonFX (Phoenix 6). Pone el cero al arrancar. Aquí viven límites de corriente, tope de voltaje, soft limits y brake |
| `IntakeIOSim.java` | Garra falsa para simulación y pruebas. Puede simular una pieza |

### Qué tiene

- **1 Kraken X44** (TalonFX), **ID 23**, en el bus `"rio"`. Los dos son provisionales.
- **Único sensor: el encoder relativo del motor** (el que trae el rotor del Kraken). **No hay limit switch ni encoder absoluto.**
- Motor siempre en **brake**. El brake no es un freno mecánico.

### El cero: la garra TIENE que estar en su posición inicial al prender

El encoder del motor es **relativo**: no sabe dónde está la garra, solo cuánto ha girado desde que arrancó el código. Por eso:

- **Al encender el robot, la posición actual se vuelve 0.** Un **deploy** o un **reinicio de código** NO cambia el cero: el motor no se apagó y conserva su posición. El código lo sabe por un archivo marcador en `/tmp` del roboRIO (`kZeroMarkerPath`), que se borra al apagar. `Garra/Config/CeroPuestoEnEsteArranque` dice si este arranque puso el cero (`true`) o lo conservó (`false`).
- **Ojo:** reiniciar solo el roboRIO (botón de reset o "Restart roboRIO") sí vuelve a poner el cero donde esté la garra. Y si el motor pierde energía sin que el roboRIO se reinicie, la posición queda mal sin aviso: usa `Garra/PonerCero`.
- **Antes de prender el robot, la garra tiene que estar en su posición inicial.** Si no lo está, el 0 queda mal, y con él todos los rangos, las posiciones de abierta y cerrada y los soft limits del TalonFX. La garra puede chocar contra sus topes.
- Si el 0 quedó mal, pon la garra a mano en su posición inicial y usa el botón `Garra/PonerCero` del dashboard (solo funciona con el robot **deshabilitado**; habilitado se ignora).

Convenciones: posición en **vueltas del motor** (rotor). **0 = posición inicial al prender.** **Positivo = cerrar.** Voltaje positivo = cerrar. Si sale al revés, se corrige con `kInverted`.

### Los tres rangos

1. **0:** la posición inicial. La garra solo está ahí al prender.
2. **Rango de trabajo** (`kWorkMinPos`..`kWorkMaxPos`, de ejemplo 20..80): en operación normal la garra nunca sale de aquí una vez que entró. Adentro están la posición **abierta** (`kOpenPos`, 25) y la **cerrada sin pieza** (`kClosedPos`, 75), que es la referencia a la que va al comer.
3. **Rango absoluto** (`kAbsMinPos`..`kAbsMaxPos`, de ejemplo 0..100): el límite que nunca se pasa en ningún modo. Lo usa el manual de calibración y también está grabado en el TalonFX como soft limits.

Tienen que ir en este orden, si no la garra **se bloquea** (ver abajo): `kAbsMinPos ≤ kWorkMinPos ≤ kOpenPos < kClosedPos ≤ kWorkMaxPos ≤ kAbsMaxPos`.

Como 0 queda debajo del rango de trabajo, desde la posición inicial la garra **solo se puede mover hacia el rango**, o sea cerrando. El primer "abrir" (LT) después de prender lleva la garra de 0 a `kOpenPos`: se mueve en el sentido de cerrar hasta llegar a la posición abierta.

### Cómo sabe si agarró una pieza

Solo con la **corriente** del motor. Cuando la garra aprieta algo, el motor se frena y la corriente sube (un "pico"). Al comer (RT):

1. La garra cierra hacia `kClosedPos`.
2. Los primeros `kGrabIgnoreSeconds` (0.25 s) ignora la corriente: al arrancar, todo motor pide mucha corriente aunque no tenga pieza.
3. **Si hay pico** (corriente ≥ `kGrabCurrentAmps` durante `kGrabDebounceSeconds`): **tiene pieza.** Pasa a `HOLDING`: deja de buscar `kClosedPos` y solo aprieta con un voltaje fijo y bajo (`kHoldVolts`), lo justo para que la pieza no se caiga.
4. **Si llega a `kClosedPos` sin pico:** **falló, no hay pieza.** La garra vuelve a abrir sola.
5. **Si pasan `kCloseTimeoutSeconds` (3 s) sin ninguna de las dos:** por seguridad, vuelve a abrir.
6. Ya con pieza, **si la garra llega a `kClosedPos`** es que la pieza se salió (se cerró por completo): vuelve a abrir sola.

**El piloto siempre puede abrir con LT**, también con pieza (menos en `FAULT`).

### Constantes de la garra (`IntakeConstants`)

| Qué es | Constante | Default | Etiqueta |
|---|---|---|---|
| CAN ID del Kraken X44 | `kMotorId` | `23` | PROVISIONAL |
| Bus CAN de la garra | `kCanBus` | `"rio"` | PROVISIONAL |
| Confirmar que el ID ya se verificó | `kCanIdConfirmed` | `false` | PROVISIONAL |
| Invertir el motor (cambiar si con voltaje positivo la garra **abre**) | `kInverted` | `false` | PROVISIONAL |
| Modo calibración (solo manual, sin detección de pieza) | `kCalibration` | `true` | Cambiar a `false` al terminar de calibrar |
| Rango absoluto: mínimo / máximo (vueltas) | `kAbsMinPos` / `kAbsMaxPos` | `0.0` / `0.90` | PROVISIONAL |
| Rango de trabajo: mínimo / máximo (vueltas) | `kWorkMinPos` / `kWorkMaxPos` | `0.4448` / `0.86` | PROVISIONAL |
| Posición abierta / cerrada sin pieza (vueltas) | `kOpenPos` / `kClosedPos` | `0.4448` / `0.8281` | PROVISIONAL |
| Error máximo para decir "llegó" (vueltas) | `kPosTolerance` | `0.01` | SUGERIDO |
| kP: voltios por vuelta de error | `kP` | `5.0` | SUGERIDO |
| Tope de voltaje al abrir y cerrar | `kMoveMaxVolts` | `1.5` | SUGERIDO |
| Voltaje fijo al cerrar (comer) | `kCloseVolts` | `0.8` | SUGERIDO |
| Voltaje de apriete con pieza | `kHoldVolts` | `0.5` | SUGERIDO |
| Voltaje del manual en calibración | `kManualVolts` | `0.6` | SUGERIDO |
| Zona de frenado antes de un límite (vueltas) / voltaje mínimo en el límite | `kLimitSlowZonePos` / `kLimitCreepVolts` | `0.15` / `0.3` | SUGERIDO |
| Tope absoluto de voltaje (código y TalonFX) | `kMaxVolts` | `4.0` | SUGERIDO |
| Corriente que cuenta como "pieza" (A) | `kGrabCurrentAmps` | `14.0` | PROVISIONAL |
| Tiempo que debe durar el pico (s) | `kGrabDebounceSeconds` | `0.1` | SUGERIDO |
| Tiempo inicial en que se ignora la corriente (s) | `kGrabIgnoreSeconds` | `0.25` | SUGERIDO |
| Tiempo máximo cerrando (s) | `kCloseTimeoutSeconds` | `3.0` | SUGERIDO |
| Tiempo máximo para abrir; si no llega, deja de empujar (s) | `kOpenTimeoutSeconds` | `3.0` | SUGERIDO |
| Límite de corriente (stator / supply, A) | `kStatorCurrentLimitAmps` / `kSupplyCurrentLimitAmps` | `25` / `20` | SUGERIDO |
| Temperatura máxima del motor (°C) | `kMaxTempCelsius` | `80.0` | SUGERIDO |
| Simulación: qué tan rápido se mueve la garra falsa | `kSimVoltsPerRotPerSec` | `0.05` | Solo simulación |

**kP en palabras:** al abrir o cerrar, el voltaje es `kP × error`, con tope de `kMoveMaxVolts`. Con `kP = 0.5`, 4 vueltas de error dan 2 V y 6 o más dan el tope de 3 V.

`kGrabCurrentAmps` tiene que quedar **debajo** de `kStatorCurrentLimitAmps`: el TalonFX nunca deja pasar más corriente que su límite, así que un umbral más alto nunca se alcanzaría.

Reglas de configuración de la garra:

- Si `kMotorId` está fuera de 0..62, **o se repite con los TalonFX del brazo** (`kLeaderMotorId`, `kFollowerMotorId`), o si los rangos no están en el orden de arriba, la garra **se bloquea** (usa una garra falsa), sale un error en el Driver Station y `Config/OK` queda en `false`.
- Si `kCanIdConfirmed` es `false` o `kCalibration` es `true`, solo avisa (y `Config/OK` también queda en `false`).

### Estados

| Estado | Qué hace el motor | Cómo sale |
|---|---|---|
| `NEUTRAL` | Neutro con brake. Es el estado al prender y al habilitar: **la garra no se mueve sola al habilitar**, espera al piloto | LT → `OPENING`. RT → `CLOSING`. En calibración, cualquier gatillo → `MANUAL` |
| `OPENING` | Va a `kOpenPos` (voltaje = `kP × error`, tope `kMoveMaxVolts`) | Llega (dentro de `kPosTolerance`) → `OPEN` |
| `OPEN` | Neutro con brake. Garra abierta | RT → `CLOSING` |
| `CLOSING` | Cierra con voltaje fijo `kCloseVolts` hacia `kClosedPos`, vigilando la corriente | Pico de corriente → `HOLDING`. Llega sin pico, o pasan `kCloseTimeoutSeconds` → `OPENING`. LT → `OPENING` |
| `HOLDING` | **Tiene pieza.** Voltaje fijo `kHoldVolts` hacia cerrar; ya no busca `kClosedPos` | LT → `OPENING`. Llega a `kClosedPos` (pieza perdida) → `OPENING` |
| `MANUAL` | Solo en calibración: ±`kManualVolts` mientras mantienes el gatillo. Sin detección de pieza | Al soltar, motor en neutro |
| `FAULT` | Falla. Motor en neutro. Rechaza todo, incluso abrir | **Solo deshabilitando** |

En calibración no existen `OPENING`, `CLOSING` ni `HOLDING`: los gatillos se vuelven manual.

### Reglas y seguridades

1. **Modo calibración** (`kCalibration = true`): RT cierra y LT abre a mano mientras los mantienes. Sin detección de pieza. Solo limita el **rango absoluto**.
2. Todo voltaje pasa por una sola función de límites (`limitVolts`), en todos los estados:
   - Tope de ±`kMaxVolts` (4 V). El TalonFX tiene el mismo tope por su cuenta.
   - **En calibración:** abrir bloqueado si la posición está en `kAbsMinPos` o menos; cerrar bloqueado si está en `kAbsMaxPos` o más.
   - **En normal:** abrir bloqueado si la posición está en `kWorkMinPos` o menos; cerrar bloqueado si está en `kWorkMaxPos` o más.
3. **Fallas que mandan a `FAULT`:** temperatura ≥ `kMaxTempCelsius`, o la configuración del TalonFX no se aplicó, o el motor no responde (`Garra/MotorOK` en `false`).
4. **Deshabilitado = motor en neutro** (con brake). Al deshabilitar, `FAULT` se limpia. Si estaba en `HOLDING`, **se queda en `HOLDING`**: al volver a habilitar sigue apretando. Así el paso de autónomo a teleop no suelta la pieza. Cualquier otro estado vuelve a `NEUTRAL`.
5. Límites de corriente, tope de voltaje, soft limits del rango absoluto y brake viven **dentro del TalonFX** y siguen activos aunque el código se trabe. Los soft limits se graban **después** de poner el cero, así que dependen de que la garra estuviera en su posición inicial al arrancar.
6. Si la configuración del TalonFX no se aplica, sale un error en el Driver Station y la garra **no se mueve** (manda neutro).

**Cómo salir de `FAULT`:** deshabilita y vuelve a habilitar. Antes, mira la causa: `Garra/TempC` y `Garra/MotorOK`. Si la causa sigue, la garra vuelve a `FAULT` en cuanto habilitas. Si fue temperatura, deja que el motor se enfríe.

### Qué verás en Elastic

Todas las claves de la garra empiezan con `Garra/`. Las más importantes están en negrita.

| Clave | Qué muestra |
|---|---|
| **`Garra/Estado`** | **`NEUTRAL`, `OPENING`, `OPEN`, `CLOSING`, `HOLDING`, `MANUAL` o `FAULT`** |
| `Garra/Calibracion` | `true` si está en modo calibración (solo manual) |
| **`Garra/PosicionRot`** | **Posición en vueltas del motor. 0 = posición inicial al prender, positivo = cerrar** |
| `Garra/MetaRot` | A qué posición va al abrir o cerrar |
| `Garra/ErrorRot` | `MetaRot` menos `PosicionRot` |
| `Garra/VelocidadRps` | Velocidad del motor (vueltas/s) |
| `Garra/Voltios` | Voltaje que el código manda, ya con todos los límites |
| `Garra/VoltiosMotor` | Voltaje que de verdad aplica el motor |
| **`Garra/Corriente`** | **Corriente del motor en A. De aquí sale `kGrabCurrentAmps`** |
| `Garra/TempC` | Temperatura del motor (°C) |
| **`Garra/TienePieza`** | **`true` en `HOLDING`** |
| `Garra/PicoCorriente` | `true` si en este ciclo la corriente está en `kGrabCurrentAmps` o más |
| `Garra/AbrirBloqueado` | `true` si ahorita no se permite voltaje para abrir |
| `Garra/CerrarBloqueado` | `true` si ahorita no se permite voltaje para cerrar |
| `Garra/EnRangoDeTrabajo` | `true` si la posición está dentro de `kWorkMinPos`..`kWorkMaxPos` |
| `Garra/MotorOK` | `false` si la configuración no se aplicó o el motor no responde (manda a `FAULT`) |
| `Garra/PonerCero` | Botón: ponlo en `true` **con el robot deshabilitado** y la posición actual se vuelve 0. Regresa solo a `false`. Habilitado se ignora |
| `Garra/Config/Invertido` | Valor de `kInverted` |
| `Garra/Config/AbsMin` / `Garra/Config/AbsMax` | Valores de `kAbsMinPos` / `kAbsMaxPos` |
| `Garra/Config/TrabajoMin` / `Garra/Config/TrabajoMax` | Valores de `kWorkMinPos` / `kWorkMaxPos` |
| `Garra/Config/Abierta` / `Garra/Config/Cerrada` | Valores de `kOpenPos` / `kClosedPos` |
| `Garra/Config/CorrientePieza` | Valor de `kGrabCurrentAmps` |

Las claves `Garra/Config/...` se publican una vez al arrancar, igual que las del brazo: sirven para confirmar que el robot tiene el código que crees.

### Procedimiento de calibración

La garra **arranca en modo calibración** (`kCalibration = true`). Sigue los pasos **en orden**. Cambia un solo valor a la vez, haz deploy y anota qué pasó. El deploy conserva el cero; solo se pone al encender el robot.

**Seguridad, siempre:**

- **Nadie con las manos en la garra** mientras el robot está habilitado. Aprieta fuerte.
- Una persona tiene la tarea de **deshabilitar** el robot, con la mano en el botón.
- Mientras no midas el rango real, los límites (0..100) son de ejemplo: **la garra puede llegar a su tope mecánico antes**. Mueve con toques cortos y mira la garra, no solo el dashboard.

1. **Confirma el ID.** En Phoenix Tuner revisa que el Kraken X44 sea **ID 23** y en qué bus está (`kCanBus`). Que no se repita con los del brazo (20, 21). Corrige `kMotorId` si no coincide y luego cambia `kCanIdConfirmed` a `true`. `Garra/MotorOK` debe marcar `true`.
2. **El cero.** Con el robot apagado, pon la garra en su **posición inicial**. Prende el robot: `Garra/PosicionRot` debe marcar **0**. Si no, pon la garra en su posición inicial y usa `Garra/PonerCero` con el robot deshabilitado.
3. **Sentido del motor (robot habilitado, en teleop).** Da **un toque corto** a RT (cerrar). Si la garra **abre**, o si `Garra/PosicionRot` **baja**: deshabilita, cambia `kInverted` y haz deploy. Al invertir, la posición cambia de signo: regresa la garra a su posición inicial y usa `Garra/PonerCero`. Revisa que `Garra/Config/Invertido` muestre el valor nuevo.
4. **Topes mecánicos → rango absoluto.** Con RT y LT, en toques cortos, lleva la garra a su tope de cerrar y a su tope de abrir, y lee `Garra/PosicionRot` en cada uno. Escribe en `kAbsMinPos` / `kAbsMaxPos` valores **un poco adentro** de esos topes (margen de unas vueltas). Si la garra se detiene y `Garra/CerrarBloqueado` marca `true` antes de llegar al tope, el tope está más lejos que `kAbsMaxPos`: súbelo un poco, haz deploy y vuelve a medir con cuidado.
5. **Abierta y cerrada → rango de trabajo.** Lleva la garra a la posición **abierta** que quieres usar y lee `Garra/PosicionRot`: ese es `kOpenPos`. Ciérrala **sin pieza** hasta donde quieres que cierre y léela: ese es `kClosedPos`. Pon `kWorkMinPos` un poco por debajo de `kOpenPos` y `kWorkMaxPos` un poco por encima de `kClosedPos`. Revisa el orden: `kAbsMinPos ≤ kWorkMinPos ≤ kOpenPos < kClosedPos ≤ kWorkMaxPos ≤ kAbsMaxPos`. Si no, la garra se bloquea y `Config/OK` queda en `false`.
6. **Corriente de pieza.** Cierra con RT **sin pieza** y anota `Garra/Corriente` mientras se mueve libre. Luego pon una pieza y ciérrala sobre ella con RT, y anota `Garra/Corriente` mientras aprieta. Escribe en `kGrabCurrentAmps` un valor **entre los dos** (más o menos a la mitad), siempre debajo de `kStatorCurrentLimitAmps`. Revisa que `Garra/Config/CorrientePieza` muestre tu valor.
7. **Sal de calibración y prueba comer.**
   - Pon `kCalibration = false` y haz deploy. `Garra/Calibracion` debe marcar `false`.
   - LT: la garra va a la posición abierta y `Garra/Estado` pasa a `OPEN`.
   - **Sin pieza**, RT: la garra cierra, llega a `kClosedPos` y **vuelve a abrir sola**. Si en vez de eso pasa a `HOLDING`, `kGrabCurrentAmps` está muy bajo: súbelo.
   - **Con pieza**, RT: `Garra/Estado` debe pasar a `HOLDING` y `Garra/TienePieza` a `true`. Si llega a cerrar y reabre, `kGrabCurrentAmps` está muy alto: bájalo (mira `Garra/PicoCorriente` y `Garra/Corriente`).
   - **Afina `kHoldVolts`:** el mínimo que **no suelte la pieza**. Más voltaje aprieta más, pero calienta el motor.
   - Con la pieza agarrada, aprieta LT: la garra debe abrir.
   - Vigila **`Garra/TempC`** mientras sostiene la pieza un rato. Si sube rápido, baja `kHoldVolts`.

### Preguntas abiertas para el alumno

- **Rango real:** ¿cuántas vueltas del motor hay entre la posición inicial, la abierta, la cerrada y los topes?
- **Corriente de pieza:** ¿hay una diferencia clara entre moverse libre y apretar la pieza? Si no, la detección no va a ser confiable.
- **Apriete:** ¿cuál es el `kHoldVolts` mínimo que sostiene la pieza sin calentar el motor?
- **Posición inicial:** ¿cómo se asegura el equipo de que la garra quede siempre en el mismo lugar antes de prender?

## 12. Limitaciones conocidas

- Sin encoders ni giroscopio en el chasis. No hay odometría, distancias en metros ni control de rumbo.
- Tiempo no es distancia. El auto de 3 s al 40 % cambia con batería, piso y peso.
- La reducción de la caja del chasis no se conoce. No hace falta para este modo.
- Los CAN IDs, tipos de controlador e inversiones son provisionales hasta confirmarlos en el robot.
- La reducción del brazo tiene mucho juego. El rotor del motor no sirve para saber el ángulo; el brazo depende del CANcoder.
- La detección de atasco del brazo es **por corriente**, con umbrales provisionales (`kJam...`). Puede dispararse de más o no dispararse. Hay que ajustarla en el robot.
- El brazo no tiene corte por temperatura. Lo protegen los límites de corriente y la detección de atasco.
- Los valores de PID y feedforward del brazo son **calculados y sin probar**. Hay que ajustarlos con el procedimiento de la sección 10.
- Los límites por ángulo, TOF, switch y atasco del brazo los aplica el código: si el loop se traba, solo quedan los límites del TalonFX (corriente, voltaje, brake).
- La garra solo tiene el encoder relativo del motor. **Si no está en su posición inicial al encender el robot, el cero queda mal** y con él todos sus rangos y los soft limits del TalonFX. No hay sensor que lo detecte.
- La detección de pieza de la garra es **solo por corriente**, con un umbral provisional (`kGrabCurrentAmps`). Una pieza muy blanda puede no dar pico, y un atorón puede parecer pieza. Hay que ajustarla en el robot.
- Los rangos y posiciones de la garra (0..100, 20..80, 25 y 75) son de ejemplo hasta medirlos con el procedimiento de la sección 11.
- El rango de trabajo y la detección de pieza de la garra los aplica el código. Si el loop se traba, solo quedan los límites del TalonFX (corriente, voltaje, soft limits del rango absoluto, brake).
- La simulación y los tests no sustituyen la prueba física supervisada.
- Ninguna configuración de software sustituye las medidas de seguridad eléctrica y mecánica.
