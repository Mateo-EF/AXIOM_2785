// Description: IO real de la Garra: 1 Kraken X44 (TalonFX) con el encoder del rotor.
// Authors: LamBot 3478
// Notes: Corriente, voltaje, brake y soft limits viven dentro del TalonFX: siguen activos aunque
//        el codigo se trabe. Los rangos de trabajo y la deteccion de pieza los aplica IntakeSubsystem.
//        El cero se pone al encender el robot; un deploy lo conserva (ver ZeroMarker).

package frc.robot.subsystems.intake;

import java.nio.file.Path;
import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.IntakeConstants;

public class IntakeIOTalonFX implements IntakeIO {

    // Al encender, el CAN puede estar ocupado: se reintenta antes de rendirse
    private static final int kConfigAttempts = 5;

    private final CANBus bus = new CANBus(IntakeConstants.kCanBus);
    private final TalonFX motor = new TalonFX(IntakeConstants.kMotorId, bus);

    // FOC apagado: requiere licencia Phoenix Pro y no la necesitamos
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(false);
    private final NeutralOut neutralRequest = new NeutralOut();

    private final StatusSignal<Angle> position = motor.getPosition();
    private final StatusSignal<AngularVelocity> velocity = motor.getVelocity();
    private final StatusSignal<Current> statorCurrent = motor.getStatorCurrent();
    private final StatusSignal<Voltage> motorVolts = motor.getMotorVoltage();
    private final StatusSignal<Temperature> temperature = motor.getDeviceTemp();

    private final ZeroMarker zeroMarker = new ZeroMarker(Path.of(IntakeConstants.kZeroMarkerPath));

    // False si alguna configuracion nunca se aplico: sin protecciones no se mueve
    private final boolean configOk;
    // True si este arranque puso el cero; false si se conservo la posicion de antes del deploy
    private final boolean zeroSetThisBoot;

    // Orden: config base -> cero del rotor (solo al encender el robot) -> soft limits
    public IntakeIOTalonFX() {
        boolean baseOk = applyWithRetries(() -> motor.getConfigurator().apply(motorConfig()),
                "config del TalonFX ID " + IntakeConstants.kMotorId);
        boolean zeroOk;
        if (zeroMarker.needsZero()) {
            // Recien encendido: el equipo garantiza que la garra esta en su posicion inicial
            zeroOk = applyWithRetries(() -> motor.setPosition(0.0), "cero del rotor");
            if (zeroOk) {
                zeroMarker.markDone();
            }
            zeroSetThisBoot = zeroOk;
        } else {
            // Deploy o reinicio de codigo: el TalonFX no se apago y conserva su posicion
            zeroOk = true;
            zeroSetThisBoot = false;
        }
        boolean limitsOk = zeroOk && applyWithRetries(
                () -> motor.getConfigurator().apply(softLimitConfig()), "soft limits");
        configOk = baseOk && zeroOk && limitsOk;
        if (!configOk) {
            DriverStation.reportError("Garra: no se pudo configurar el TalonFX. Revisa CAN e ID. "
                    + "La garra queda deshabilitada hasta reiniciar el codigo.", false);
        }
        motor.setControl(neutralRequest);
    }

    // Brake, inversion, limites de corriente y de voltaje. Soft limits apagados hasta tener el cero
    private static TalonFXConfiguration motorConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        // Brake: la garra se queda donde esta al quedar en neutro
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = IntakeConstants.kInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        // Stator: tambien topa la fuerza del apriete con pieza
        config.CurrentLimits.StatorCurrentLimit = IntakeConstants.kStatorCurrentLimitAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = IntakeConstants.kSupplyCurrentLimitAmps;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        // Tope de voltaje en el propio TalonFX, por si el codigo pidiera de mas
        config.Voltage.PeakForwardVoltage = IntakeConstants.kMaxVolts;
        config.Voltage.PeakReverseVoltage = -IntakeConstants.kMaxVolts;

        config.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;
        config.SoftwareLimitSwitch.ReverseSoftLimitEnable = false;
        return config;
    }

    // Soft limits del TalonFX en el rango absoluto (vueltas del rotor desde el cero)
    private static SoftwareLimitSwitchConfigs softLimitConfig() {
        SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
        limits.ForwardSoftLimitThreshold = IntakeConstants.kAbsMaxPos;
        limits.ForwardSoftLimitEnable = true;
        limits.ReverseSoftLimitThreshold = IntakeConstants.kAbsMinPos;
        limits.ReverseSoftLimitEnable = true;
        return limits;
    }

    // Aplica una configuracion hasta kConfigAttempts veces; reporta si nunca se pudo
    private static boolean applyWithRetries(Supplier<StatusCode> apply, String what) {
        StatusCode status = apply.get();
        for (int i = 1; i < kConfigAttempts && !status.isOK(); i++) {
            status = apply.get();
        }
        if (!status.isOK()) {
            DriverStation.reportError("Garra: fallo " + what + " (" + status + ")", false);
        }
        return status.isOK();
    }

    // Voltaje al motor. Sin configuracion valida manda neutro
    @Override
    public void setVoltage(double volts) {
        if (!configOk) {
            motor.setControl(neutralRequest);
            return;
        }
        motor.setControl(voltageRequest.withOutput(volts));
    }

    // Neutro con brake
    @Override
    public void stop() {
        motor.setControl(neutralRequest);
    }

    @Override
    public double getPositionRot() {
        return position.refresh().getValueAsDouble();
    }

    @Override
    public double getVelocityRps() {
        return velocity.refresh().getValueAsDouble();
    }

    @Override
    public double getStatorCurrentAmps() {
        return statorCurrent.refresh().getValueAsDouble();
    }

    @Override
    public double getAppliedVolts() {
        return motorVolts.refresh().getValueAsDouble();
    }

    @Override
    public double getTempCelsius() {
        return temperature.refresh().getValueAsDouble();
    }

    // OK solo con la config aplicada y la posicion llegando bien (desconectado = timeout)
    @Override
    public boolean isOk() {
        return configOk && BaseStatusSignal.refreshAll(position).isOK();
    }

    // Re-pone el cero (los soft limits quedan medidos desde el nuevo cero) y deja el marcador
    @Override
    public void zeroPosition() {
        if (applyWithRetries(() -> motor.setPosition(0.0), "cero del rotor")) {
            zeroMarker.markDone();
        }
    }

    @Override
    public boolean isZeroSetThisBoot() {
        return zeroSetThisBoot;
    }
}
