package frc.robot.subsystems.hood.io;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.*;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.CoastOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;
import frc.robot.utils.PhoenixUtils;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class HoodIOTalonFX extends HoodIO {
    private final TalonFX motor = new TalonFX(RobotMap.CANBUS.HOOD_ID);
    private final PositionVoltage positionControl = new PositionVoltage(Degrees.zero()).withSlot(0);
    private final VoltageOut voltageOut = new VoltageOut(Volts.zero());

    private final TalonFXConfiguration motorConfig = new TalonFXConfiguration();
    
    private final Slot0Configs motorSlot0Configs;

    public HoodIOTalonFX(LogFieldsTable fieldsTable) {
        super(fieldsTable);

        MotorOutputConfigs motorOutputConfigs = motorConfig.MotorOutput;
        motorOutputConfigs.NeutralMode = NeutralModeValue.Brake;

        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = CURRENT_LIMIT.in(Amps);

        motorConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        motorConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;

        motorSlot0Configs = motorConfig.Slot0;
        motorSlot0Configs.kS = kS;
        motorSlot0Configs.kV = kV;
        motorSlot0Configs.kP = kP;
        motorSlot0Configs.kI = kI;
        motorSlot0Configs.kD = kD;

        PhoenixUtils.tryUntilOk(5, () -> motor.getConfigurator().apply(motorConfig));
    }

    @Override
    protected Current getCurrent() {
        return motor.getStatorCurrent().getValue();
    }

    @Override
    protected Angle getAngle() {
        return motor.getPosition().getValue();
    }
    
    @Override
    public void setCurrentLimit(Current newCurrentLimit) {
        motorConfig.CurrentLimits.StatorCurrentLimit = newCurrentLimit.in(Amps);
        motor.getConfigurator().apply(motorConfig);
    }

    @Override
    public void setAngle(Angle angle) {
        motor.setControl(positionControl.withPosition(angle));
    }

    @Override
    public void setOpenLoopVoltage(Voltage voltage) {
        motor.setControl(voltageOut.withOutput(voltage));
    }

    @Override
    public void coast() {
        motor.setControl(new CoastOut());
    }
}
