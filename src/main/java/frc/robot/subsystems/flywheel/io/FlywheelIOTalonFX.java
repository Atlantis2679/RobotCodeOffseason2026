package frc.robot.subsystems.flywheel.io;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.flywheel.FlywheelConstants.*;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.RobotMap;
import frc.robot.utils.PhoenixUtils;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class FlywheelIOTalonFX extends FlywheelIO {
    private final TalonFX motor1 = new TalonFX(RobotMap.CANBUS.FLYWHEEL1_ID);
    private final TalonFX motor2 = new TalonFX(RobotMap.CANBUS.FLYWHEEL2_ID);
    private final TalonFX motor3 = new TalonFX(RobotMap.CANBUS.FLYWHEEL3_ID);
    private final TalonFX motor4 = new TalonFX(RobotMap.CANBUS.FLYWHEEL4_ID);

    private final VelocityVoltage velocityControl = new VelocityVoltage(RPM.zero()).withSlot(0);
    private final VoltageOut voltageOut = new VoltageOut(Volts.zero());

    private final Slot0Configs motorSlot0Configs;

    public FlywheelIOTalonFX(LogFieldsTable fieldsTable) {
        super(fieldsTable);

        TalonFXConfiguration motorConfig = new TalonFXConfiguration();

        MotorOutputConfigs motorOutputConfigs = motorConfig.MotorOutput;
        motorOutputConfigs.Inverted = InvertedValue.CounterClockwise_Positive;
        motorOutputConfigs.NeutralMode = NeutralModeValue.Coast;

        motorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        motorConfig.CurrentLimits.StatorCurrentLimit = STATOR_CURRENT_LIMIT.in(Amps);
        motorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        motorConfig.CurrentLimits.SupplyCurrentLimit = SUPPLY_CURRENT_LIMIT.in(Amps);
        motorConfig.CurrentLimits.SupplyCurrentLowerLimit = SUPPLY_CURRENT_LOWER_LIMIT.in(Amps);
        motorConfig.CurrentLimits.SupplyCurrentLowerTime = SUPPLY_CURRENT_LOWER_TIME.in(Seconds);

        motorConfig.Feedback.SensorToMechanismRatio = GEAR_RATIO;

        motorSlot0Configs = motorConfig.Slot0;
        motorSlot0Configs.kS = kS;
        motorSlot0Configs.kV = kV;
        motorSlot0Configs.kA = kA;
        motorSlot0Configs.kP = kP;

        PhoenixUtils.tryUntilOk(5, () -> motor1.getConfigurator().apply(motorConfig));
        PhoenixUtils.tryUntilOk(5, () -> motor2.getConfigurator().apply(motorConfig));
        PhoenixUtils.tryUntilOk(5, () -> motor3.getConfigurator().apply(motorConfig
            .withMotorOutput(motorOutputConfigs.withInverted(InvertedValue.Clockwise_Positive))));
        PhoenixUtils.tryUntilOk(5, () -> motor4.getConfigurator().apply(motorConfig
            .withMotorOutput(motorOutputConfigs.withInverted(InvertedValue.Clockwise_Positive))));

        int leaderId = motor2.getDeviceID();
        motor1.setControl(new Follower(leaderId, MotorAlignmentValue.Aligned));
        motor3.setControl(new Follower(leaderId, MotorAlignmentValue.Opposed));
        motor4.setControl(new Follower(leaderId, MotorAlignmentValue.Opposed));
    }

    @Override
    protected Current[] getCurrents() {
        return new Current[] {
            motor1.getTorqueCurrent().getValue(),
            motor2.getTorqueCurrent().getValue(),
            motor3.getTorqueCurrent().getValue(),
            motor4.getTorqueCurrent().getValue(),
        };
    }

    @Override
    protected AngularVelocity getVelocity() {
        return motor1.getVelocity().getValue();
    }

    @Override
    protected Angle getAngle() {
        return motor1.getPosition().getValue();
    }

    @Override
    public void setVelocity(AngularVelocity velocity) {
        motor1.setControl(velocityControl.withVelocity(velocity));
    }

    @Override
    public void setOpenLoopVoltage(Voltage voltage) {
        motor1.setControl(voltageOut.withOutput(voltage));
    }
}
