package frc.robot.subsystems.slaptake.io;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import frc.robot.RobotMap;
import team2679.atlantiskit.logfields.LogFieldsTable;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.*;

public class SlaptakeIOTalonFX extends SlaptakeIO {
    private TalonFX motor = new TalonFX(RobotMap.CANBUS.FOURBAR_ID);
    private DutyCycleEncoder encoder = new DutyCycleEncoder(RobotMap.DIO.SLAPTAKE_ENCODER_ID);
    private VoltageOut voltageControl = new VoltageOut(Volts.zero());
    
    public SlaptakeIOTalonFX(LogFieldsTable logFieldsTable){
        super(logFieldsTable);
        TalonFXConfiguration config = new TalonFXConfiguration();
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT.in(Amps);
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
    public void setVoltage(Voltage voltage) {
        motor.setControl(voltageControl.withOutput(voltage));
    }
}
