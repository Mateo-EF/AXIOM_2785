// Description: IO real del Brazo: 2 Kraken X60 (TalonFX), CANcoder, switch magnetico y TOF.
// Authors: LamBot 3478
// Notes: Corriente, voltaje y brake viven dentro del TalonFX: siguen activos aunque el codigo se
//        trabe. Los limites de angulo, el switch y el TOF los aplica ArmSubsystem con el loop.

package frc.robot.subsystems.arm;

import java.util.function.Supplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.playingwithfusion.TimeOfFlight;
import com.playingwithfusion.TimeOfFlight.RangingMode;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.DriverStation;
import frc.robot.Constants.ArmConstants;

public class ArmIOHardware implements ArmIO {

    // Al encender, el CAN puede estar ocupado: se reintenta antes de rendirse
    private static final int kConfigAttempts = 5;
    private static final double kDegreesPerRotation = 360.0;
    // Rango del CANcoder: +-0.5 vuelta, asi el angulo sale en -180..180
    private static final double kEncoderDiscontinuityRotations = 0.5;

    private final CANBus bus = new CANBus(ArmConstants.kCanBus);
    private final TalonFX leader = new TalonFX(ArmConstants.kLeaderMotorId, bus);
    private final TalonFX follower = new TalonFX(ArmConstants.kFollowerMotorId, bus);
    private final CANcoder encoder = new CANcoder(ArmConstants.kEncoderId, bus);
    private final DigitalInput backSwitch = new DigitalInput(ArmConstants.kBackSwitchDio);
    private final TimeOfFlight tof = new TimeOfFlight(ArmConstants.kTofId);

    // FOC apagado: requiere licencia Phoenix Pro y no la necesitamos
    private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(false);
    private final NeutralOut neutralRequest = new NeutralOut();

    private final StatusSignal<Angle> absolutePosition = encoder.getAbsolutePosition();
    private final StatusSignal<AngularVelocity> encoderVelocity = encoder.getVelocity();
    private final StatusSignal<Angle> leaderPosition = leader.getPosition();
    private final StatusSignal<Current> leaderCurrent = leader.getStatorCurrent();
    private final StatusSignal<Current> followerCurrent = follower.getStatorCurrent();
    private final StatusSignal<AngularVelocity> leaderVelocity = leader.getRotorVelocity();
    private final StatusSignal<AngularVelocity> followerVelocity = follower.getRotorVelocity();
    private final StatusSignal<Voltage> leaderVolts = leader.getMotorVoltage();
    private final StatusSignal<Voltage> followerVolts = follower.getMotorVoltage();

    // False si alguna configuracion nunca se aplico: sin protecciones no se mueve
    private final boolean configOk;

    // Configura motores, encoder y TOF; si algo falla, avisa y no mueve el brazo
    public ArmIOHardware() {
        boolean leaderOk = applyWithRetries(() -> leader.getConfigurator().apply(motorConfig()),
                "TalonFX lider ID " + ArmConstants.kLeaderMotorId);
        // Misma config que el lider y SIN soft limits: los limites los aplica el subsistema
        // con el encoder. La inversion del seguidor la decide Follower (Aligned/Opposed)
        boolean followerOk = applyWithRetries(() -> follower.getConfigurator().apply(motorConfig()),
                "TalonFX seguidor ID " + ArmConstants.kFollowerMotorId);
        boolean encoderOk = applyWithRetries(() -> encoder.getConfigurator().apply(encoderConfig()),
                "CANcoder ID " + ArmConstants.kEncoderId);
        configOk = leaderOk && followerOk && encoderOk;

        // Modo corto: el brazo queda a pocos cm del sensor
        tof.setRangingMode(RangingMode.Short, ArmConstants.kTofSampleMs);

        if (configOk) {
            MotorAlignmentValue alignment = ArmConstants.kFollowerOpposesLeader
                    ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned;
            follower.setControl(new Follower(ArmConstants.kLeaderMotorId, alignment));
        } else {
            follower.setControl(neutralRequest);
            DriverStation.reportError("Brazo: no se pudo configurar el hardware. Revisa CAN e IDs. "
                    + "El brazo queda deshabilitado hasta reiniciar el codigo.", false);
        }
        leader.setControl(neutralRequest);
    }

    // Config comun de los dos Kraken: brake, inversion, limites de corriente y de voltaje
    private static TalonFXConfiguration motorConfig() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        // Brake: el brazo no cae por su peso al quedar en neutro
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = ArmConstants.kLeaderInverted
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive;

        config.CurrentLimits.StatorCurrentLimit = ArmConstants.kStatorCurrentLimitAmps;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = ArmConstants.kSupplyCurrentLimitAmps;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        // Tope de voltaje en el propio TalonFX, por si el codigo pidiera de mas
        config.Voltage.PeakForwardVoltage = ArmConstants.kMaxVolts;
        config.Voltage.PeakReverseVoltage = -ArmConstants.kMaxVolts;
        return config;
    }

    // CANcoder: sentido configurable, rango -180..180 y offset 0 (el offset se resta en codigo)
    private static CANcoderConfiguration encoderConfig() {
        CANcoderConfiguration config = new CANcoderConfiguration();
        config.MagnetSensor.SensorDirection = ArmConstants.kEncoderInverted
                ? SensorDirectionValue.Clockwise_Positive
                : SensorDirectionValue.CounterClockwise_Positive;
        config.MagnetSensor.AbsoluteSensorDiscontinuityPoint = kEncoderDiscontinuityRotations;
        config.MagnetSensor.MagnetOffset = 0.0;
        return config;
    }

    // Aplica una configuracion hasta kConfigAttempts veces; reporta si nunca se pudo
    private static boolean applyWithRetries(Supplier<StatusCode> apply, String device) {
        StatusCode status = apply.get();
        for (int i = 1; i < kConfigAttempts && !status.isOK(); i++) {
            status = apply.get();
        }
        if (!status.isOK()) {
            DriverStation.reportError("Brazo: fallo la configuracion de " + device + " (" + status + ")", false);
        }
        return status.isOK();
    }

    // Voltaje al lider. Sin configuracion valida manda neutro
    @Override
    public void setVoltage(double volts) {
        if (!configOk) {
            leader.setControl(neutralRequest);
            return;
        }
        leader.setControl(voltageRequest.withOutput(volts));
    }

    // Neutro con brake; el seguidor copia al lider
    @Override
    public void stop() {
        leader.setControl(neutralRequest);
    }

    @Override
    public double getEncoderAbsoluteDeg() {
        absolutePosition.refresh();
        return absolutePosition.getValueAsDouble() * kDegreesPerRotation;
    }

    @Override
    public double getEncoderVelocityDegPerSec() {
        encoderVelocity.refresh();
        return encoderVelocity.getValueAsDouble() * kDegreesPerRotation;
    }

    // OK solo si la ultima lectura del angulo llego bien (desconectado = timeout)
    @Override
    public boolean isEncoderOk() {
        return BaseStatusSignal.refreshAll(absolutePosition).isOK();
    }

    // Lectura invalida = no detectado (sin objetivo el TOF reporta invalido)
    @Override
    public boolean isLowerLimitDetected() {
        return tof.isRangeValid() && tof.getRange() <= ArmConstants.kTofDetectMm;
    }

    // Traduce el nivel del DIO segun como esta cableado el switch
    @Override
    public boolean isBackSwitchPressed() {
        return ArmConstants.kSwitchPressedIsLow ? !backSwitch.get() : backSwitch.get();
    }

    @Override
    public double getTofRangeMm() {
        return tof.getRange();
    }

    @Override
    public boolean isTofRangeValid() {
        return tof.isRangeValid();
    }

    @Override
    public boolean isTofConnected() {
        return tof.isConnected();
    }

    @Override
    public double getStatorCurrentAmps() {
        return leaderCurrent.refresh().getValueAsDouble();
    }

    @Override
    public double getFollowerStatorCurrentAmps() {
        return followerCurrent.refresh().getValueAsDouble();
    }

    @Override
    public double getLeaderVelocityRps() {
        return leaderVelocity.refresh().getValueAsDouble();
    }

    @Override
    public double getFollowerVelocityRps() {
        return followerVelocity.refresh().getValueAsDouble();
    }

    @Override
    public double getLeaderAppliedVolts() {
        return leaderVolts.refresh().getValueAsDouble();
    }

    @Override
    public double getFollowerAppliedVolts() {
        return followerVolts.refresh().getValueAsDouble();
    }

    // Rotaciones del rotor -> grados del brazo. Se reinicia al prender: solo referencia
    @Override
    public double getMotorAngleDeg() {
        return leaderPosition.refresh().getValueAsDouble()
                / ArmConstants.kMotorToArmReduction * kDegreesPerRotation;
    }
}
