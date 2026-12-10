package frc.robot.subsystems.slaptake.io;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import frc.robot.RobotMap;
import frc.robot.utils.PhoenixUtils;
import team2679.atlantiskit.logfields.LogFieldsTable;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.*;

public class SlaptakeIOTalonFX extends SlaptakeIO {
    private final TalonFX motor = new TalonFX(RobotMap.CANBUS.SLAPTAKE_ID);
    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    private final DutyCycleEncoder encoder = new DutyCycleEncoder(RobotMap.DIO.SLAPTAKE_ENCODER_ID);
    private final VoltageOut voltageControl = new VoltageOut(Volts.zero());
    
    public SlaptakeIOTalonFX(LogFieldsTable fieldsTable){
        super(fieldsTable);
        
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT.in(Amps);
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        PhoenixUtils.tryUntilOk(5, () -> motor.getConfigurator().apply(motorConfig));
    }

    @Override
    protected Current getCurrent() {
        return motor.getTorqueCurrent().getValue();
    }

    @Override
    protected Angle getAngle() {
        return Rotations.of(encoder.get());
    }

    @Override
    protected boolean isEncoderConnected() {
        return encoder.isConnected();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        // motor.setControl(voltageControl.withOutput(voltage));
    }
}
