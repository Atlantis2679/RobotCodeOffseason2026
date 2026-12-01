package frc.robot.subsystems.index.io;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.subsystems.index.IndexConstants.*;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;
import frc.robot.utils.PhoenixUtils;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class IndexIOTalonFX extends IndexIO{
    private TalonFX motor = new TalonFX(RobotMap.CANBUS.FEEDER_ID);    
    
    public IndexIOTalonFX(LogFieldsTable fieldsTable){
        super(fieldsTable);

        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT.in(Amps);

        PhoenixUtils.tryUntilOk(5, () -> motor.getConfigurator().apply(motorConfig));
    }

    @Override
    protected Current getCurrent() {
        return motor.getSupplyCurrent().getValue();
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setVoltage(voltage.in(Units.Volts));
    }
}
