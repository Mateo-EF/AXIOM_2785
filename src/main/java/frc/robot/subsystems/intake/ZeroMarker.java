// Description: Marcador en archivo para saber si el cero de la garra ya se puso en este encendido.
// Authors: LamBot 3478
// Notes: En el roboRIO /tmp se borra al apagar y sobrevive a deploys y reinicios de codigo: el cero
//        se pone al encender el robot; un deploy lo conserva. Separado del hardware para probarlo.

package frc.robot.subsystems.intake;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import edu.wpi.first.wpilibj.DriverStation;

public final class ZeroMarker {

    private final Path path;

    public ZeroMarker(Path path) {
        this.path = path;
    }

    // True si en este encendido aun no se ha puesto el cero (no existe el marcador)
    public boolean needsZero() {
        try {
            return !Files.exists(path);
        } catch (SecurityException e) {
            // Sin poder leer el marcador lo seguro es asumir que el robot se acaba de encender
            return true;
        }
    }

    // Deja el marcador creado. Si no se puede, avisa y sigue: nunca debe tronar el robot
    public boolean markDone() {
        try {
            Files.writeString(path, "");
            return true;
        } catch (IOException | SecurityException e) {
            DriverStation.reportWarning("Garra: no se pudo crear el marcador del cero (" + path + "): "
                    + e.getMessage() + ". El proximo deploy volvera a poner el cero.", false);
            return false;
        }
    }
}
