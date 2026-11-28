package frc.robot.subsystems.roller.io;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;
import frc.robot.utils.PhoenixUtils;
import team2679.atlantiskit.logfields.LogFieldsTable;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.subsystems.roller.RollerConstants.*;

public class RollerIOTalonFX extends RollerIO{
    private TalonFX motor = new TalonFX(RobotMap.CANBUS.ROLLER_ID);
    private VoltageOut voltageOut = new VoltageOut(0);

    public RollerIOTalonFX(LogFieldsTable fieldsTable){
        super(fieldsTable);
        TalonFXConfiguration motorConfig = new TalonFXConfiguration();
        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT.in(Amps);
        motorConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        PhoenixUtils.tryUntilOk(5, () -> motor.getConfigurator().apply(motorConfig));
    }

    public void setVoltage(Voltage voltage){
        motor.setControl(voltageOut.withOutput(voltage));
    }

    @Override
    protected Current getCurrent() {
        return motor.getTorqueCurrent().getValue();
    }

}
