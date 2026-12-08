// Description: Arma subsistemas, controles, selector de autonomo y validaciones.
// Authors: LamBot 3478

package frc.robot;

import java.util.ArrayList;
import java.util.List;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ArmConstants;
import frc.robot.Constants.AutoConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.IntakeConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.Constants.SubsystemFlags;
import frc.robot.commands.Autos;
import frc.robot.subsystems.Subsistema1;
import frc.robot.subsystems.arm.ArmIOHardware;
import frc.robot.subsystems.arm.ArmIOSim;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.drive.DriveIOCTRE;
import frc.robot.subsystems.drive.DriveIOSim;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.intake.IntakeIOSim;
import frc.robot.subsystems.intake.IntakeIOTalonFX;
import frc.robot.subsystems.intake.IntakeSubsystem;
import frc.robot.util.AllianceSelector;

public class RobotContainer {

    private final DriveSubsystem drive;
    private final ArmSubsystem arm;
    private final IntakeSubsystem intake;
    // Listo para el reto: aun sin hardware
    @SuppressWarnings("unused")
    private final Subsistema1 subsistema1 = new Subsistema1();
    private final AllianceSelector alliance = new AllianceSelector();

    // Un solo piloto controla todo el robot
    private final CommandXboxController driver =
            new CommandXboxController(OperatorConstants.kDriverControllerPort);

    private final SendableChooser<Command> autoChooser = new SendableChooser<>();

    // Valida la configuracion, publica el selector y conecta controles
    public RobotContainer() {
        // Junta los problemas del chasis, brazo, garra y banderas para reportarlos y para Config/OK
        List<String> problems = new ArrayList<>(DriveConstants.validate());
        problems.addAll(ArmConstants.validate());
        problems.addAll(IntakeConstants.validate());
        problems.addAll(SubsystemFlags.validate());
        List<String> blocking = new ArrayList<>(DriveConstants.blockingErrors());
        blocking.addAll(ArmConstants.blockingErrors());
        blocking.addAll(IntakeConstants.blockingErrors());
        for (String problem : problems) {
            if (blocking.contains(problem)) {
                DriverStation.reportError(problem, false);
            } else {
                DriverStation.reportWarning(problem, false);
            }
        }
        if (DriveConstants.hasBlockingErrors()) {
            DriverStation.reportError("chasis deshabilitado: corrige los IDs en Constants", false);
        }
        if (ArmConstants.hasBlockingErrors()) {
            DriverStation.reportError("brazo deshabilitado: corrige los IDs en Constants", false);
        }
        if (IntakeConstants.hasBlockingErrors()) {
            DriverStation.reportError("garra deshabilitada: corrige el ID o los rangos en Constants", false);
        }
        // Cada mecanismo usa su hardware real solo si su bandera esta en true, no es
        // simulacion y sus IDs son validos. Si no, corre con la IO falsa y no mueve nada
        boolean sim = RobotBase.isSimulation();
        boolean driveReal = usesRealHardware(
                SubsystemFlags.kDriveEnabled, sim, DriveConstants.hasBlockingErrors());
        boolean armReal = usesRealHardware(
                SubsystemFlags.kArmEnabled, sim, ArmConstants.hasBlockingErrors());
        boolean intakeReal = usesRealHardware(
                SubsystemFlags.kIntakeEnabled, sim, IntakeConstants.hasBlockingErrors());
        drive = new DriveSubsystem(driveReal ? new DriveIOCTRE() : new DriveIOSim());
        arm = new ArmSubsystem(armReal ? new ArmIOHardware() : new ArmIOSim());
        intake = new IntakeSubsystem(intakeReal ? new IntakeIOTalonFX() : new IntakeIOSim());
        SmartDashboard.putBoolean("Config/OK", problems.isEmpty());
        // Para ver en Elastic que mecanismos estan prendidos por bandera
        SmartDashboard.putBoolean("Config/ChasisHabilitado", SubsystemFlags.kDriveEnabled);
        SmartDashboard.putBoolean("Config/BrazoHabilitado", SubsystemFlags.kArmEnabled);
        SmartDashboard.putBoolean("Config/GarraHabilitada", SubsystemFlags.kIntakeEnabled);

        autoChooser.setDefaultOption(AutoConstants.kDoNothingName, Autos.doNothing(drive));
        autoChooser.addOption(AutoConstants.kForwardName, Autos.forwardForTime(drive));
        SmartDashboard.putData("Autonomo/Selector", autoChooser);

        configureBindings();
    }

    // Hardware real solo con la bandera en true, fuera de simulacion y con IDs validos
    public static boolean usesRealHardware(boolean enabled, boolean simulation, boolean blockingErrors) {
        return enabled && !simulation && !blockingErrors;
    }

    // Un solo piloto: stick izquierdo avance, derecho giro, LB modo lento,
    // A/B/Y niveles del brazo, Start entra/sale del manual (stick derecho Y mueve el brazo),
    // RT comer (cerrar) y LT abrir la garra
    private void configureBindings() {
        // En manual el stick derecho es solo del brazo: el chasis recibe giro 0, asi
        // un giro accidental no mueve el robot
        drive.setDefaultCommand(drive.teleopDriveCommand(
                driver::getLeftY,
                () -> arm.getState() == ArmSubsystem.State.MANUAL ? 0.0 : driver.getRightX(),
                driver.button(OperatorConstants.kSlowModeButton)));

        // Brazo, solo en teleop: un toque pide un nivel (en calibracion no hacen nada)
        bindArmPosition(OperatorConstants.kArmFloorButton, ArmSubsystem.State.FLOOR);
        bindArmPosition(OperatorConstants.kArmMidButton, ArmSubsystem.State.MID);
        bindArmPosition(OperatorConstants.kArmUpButton, ArmSubsystem.State.UP);
        driver.button(OperatorConstants.kArmManualButton).and(DriverStation::isTeleopEnabled)
                .toggleOnTrue(arm.manualCommand(driver::getRightY));

        // Garra, solo en teleop. Normal: un toque de RT come, un toque de LT abre.
        // Calibracion: manual mientras se mantiene el gatillo. Cada gatillo solo agenda el
        // comando de su modo
        driver.rightTrigger(OperatorConstants.kTriggerThreshold).and(DriverStation::isTeleopEnabled)
                .and(() -> !intake.isCalibration()).onTrue(intake.closeCommand());
        driver.leftTrigger(OperatorConstants.kTriggerThreshold).and(DriverStation::isTeleopEnabled)
                .and(() -> !intake.isCalibration()).onTrue(intake.openCommand());
        driver.rightTrigger(OperatorConstants.kTriggerThreshold).and(DriverStation::isTeleopEnabled)
                .and(() -> intake.isCalibration()).whileTrue(intake.manualCommand(1.0));
        driver.leftTrigger(OperatorConstants.kTriggerThreshold).and(DriverStation::isTeleopEnabled)
                .and(() -> intake.isCalibration()).whileTrue(intake.manualCommand(-1.0));

        // TODO (reto): bindings de subsistema1, por ejemplo:
        // driver.x().whileTrue(subsistema1.algunComando());
    }

    // Un boton del piloto pide un nivel del brazo. En calibracion ni se agenda el comando:
    // asi el boton no interrumpe el manual
    private void bindArmPosition(int button, ArmSubsystem.State level) {
        driver.button(button).and(DriverStation::isTeleopEnabled).and(() -> !arm.isCalibration())
                .onTrue(arm.positionCommand(level));
    }

    // Autonomo elegido en el dashboard; si no hay, no hace nada
    public Command getAutonomousCommand() {
        Command selected = autoChooser.getSelected();
        return selected != null ? selected : Autos.doNothing(drive);
    }

    // Se llama cada ciclo desde Robot
    public void periodic() {
        alliance.periodic();
    }
}
