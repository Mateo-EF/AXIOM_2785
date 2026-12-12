// Description: Fabrica de comandos autonomos.
// Authors: LamBot 3478
// Notes: Tiempo no es distancia: depende de la bateria, el piso y la reduccion.

package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants.AutoConstants;
import frc.robot.subsystems.arm.ArmSubsystem;
import frc.robot.subsystems.drive.DriveSubsystem;
import frc.robot.subsystems.intake.IntakeSubsystem;

public final class Autos {

    private Autos() {}

    // No hace nada: solo asegura el chasis detenido
    public static Command doNothing(DriveSubsystem drive) {
        return drive.runOnce(drive::stop).withName(AutoConstants.kDoNothingName);
    }

    // Mueve el chasis por tiempo y luego frena
    public static Command driveForTime(DriveSubsystem drive, double left, double right, double seconds) {
        return drive.run(() -> drive.setOutputs(left, right))
                .withTimeout(seconds)
                .finallyDo(drive::stop);
    }

    public static Command l3Score(DriveSubsystem drive, ArmSubsystem arm, IntakeSubsystem intake) {
        double speed = AutoConstants.kL3DrivePercent;
        double turn = AutoConstants.kL3TurnPercent;
        double turnTime = AutoConstants.kL3Turn90Seconds;
        double pause = AutoConstants.kL3PauseSeconds;

        return Commands.sequence(
                // 1. Girar 90 grados a la derecha
                driveForTime(drive, turn, -turn, turnTime),
                Commands.waitSeconds(pause),
                // 2. Avanzar 2 s
                driveForTime(drive, speed, speed, AutoConstants.kL3FirstForwardSeconds),
                Commands.waitSeconds(pause),
                // 3. Girar 90 grados a la izquierda 
                driveForTime(drive, -turn, turn, turnTime),
                Commands.waitSeconds(pause),
                // 4. Avanzar 5 s
                driveForTime(drive, speed, speed, AutoConstants.kL3SecondForwardSeconds),
                Commands.waitSeconds(pause),
                // 5. Girar 90 grados a la izquierda
                driveForTime(drive, -turn, turn, turnTime),
                Commands.waitSeconds(pause),
                // 6. Retrocederb
                driveForTime(drive, -speed, -speed, AutoConstants.kL3BackSeconds),
                Commands.waitSeconds(pause),
                // 7. Subir el brazo a 100 grados
                Commands.deadline(
                        Commands.waitSeconds(AutoConstants.kL3ArmSeconds),
                        arm.positionCommand(ArmSubsystem.State.UP)),
                // 8. Abrir la garra
                Commands.deadline(
                        Commands.waitSeconds(AutoConstants.kL3IntakeSeconds),
                        intake.openCommand())   /* */        
        ).withName(AutoConstants.kL3ScoreName);
    }

    // Avanza recto por tiempo; el finallyDo garantiza el paro aunque se cancele
    public static Command forwardForTime(DriveSubsystem drive) {
        return drive.run(() -> drive.setOutputs(AutoConstants.kForwardPercent, AutoConstants.kForwardPercent))
                .withTimeout(AutoConstants.kForwardSeconds)
                .finallyDo(drive::stop)
                .withName(AutoConstants.kForwardName);
    }
}