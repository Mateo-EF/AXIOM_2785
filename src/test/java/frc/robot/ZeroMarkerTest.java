// Description: Pruebas del marcador del cero de la garra (cero solo al encender el robot).
// Authors: LamBot 3478
// Notes: Usa un directorio temporal de JUnit en lugar de /tmp del roboRIO.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import edu.wpi.first.hal.HAL;
import frc.robot.Constants.IntakeConstants;
import frc.robot.subsystems.intake.ZeroMarker;

public class ZeroMarkerTest {

    @TempDir
    Path tempDir;

    @BeforeEach
    public void setUp() {
        // El aviso de falla usa DriverStation
        assertTrue(HAL.initialize(500, 0), "no se pudo inicializar el HAL");
    }

    @AfterEach
    public void tearDown() {
        HAL.shutdown();
    }

    // Primer arranque tras encender: no hay marcador, hay que poner el cero
    @Test
    public void firstBootNeedsZero() {
        ZeroMarker marker = new ZeroMarker(tempDir.resolve("garra_cero_listo"));
        assertTrue(marker.needsZero());
    }

    // Tras marcarlo, un deploy (nuevo arranque del codigo) ya no pone el cero
    @Test
    public void markerPresentSkipsZero() {
        Path path = tempDir.resolve("garra_cero_listo");
        assertTrue(new ZeroMarker(path).markDone());
        assertTrue(Files.exists(path));
        assertFalse(new ZeroMarker(path).needsZero());
        // Marcar otra vez (boton PonerCero) no falla
        assertTrue(new ZeroMarker(path).markDone());
    }

    // Si no se puede escribir el marcador, avisa y sigue sin lanzar excepcion
    @Test
    public void unwritableMarkerDoesNotThrow() throws IOException {
        Path notADir = Files.createFile(tempDir.resolve("archivo"));
        ZeroMarker marker = new ZeroMarker(notADir.resolve("garra_cero_listo"));
        assertTrue(marker.needsZero());
        assertFalse(marker.markDone());
        assertTrue(marker.needsZero());
    }

    // El marcador vive en /tmp: se borra al apagar el roboRIO
    @Test
    public void markerPathIsInTmp() {
        assertTrue(IntakeConstants.kZeroMarkerPath.startsWith("/tmp/"));
    }
}
