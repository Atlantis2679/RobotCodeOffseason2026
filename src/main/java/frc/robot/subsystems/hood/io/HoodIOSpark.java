package frc.robot.subsystems.hood.io;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Rotations;
import static frc.robot.RobotMap.CANBUS.HOOD_ID;
import static frc.robot.subsystems.hood.HoodConstants.CURRENT_LIMIT;
import static frc.robot.subsystems.hood.HoodConstants.GEAR_RATIO;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class HoodIOSpark extends HoodIO {
    private final SparkMax motor = new SparkMax(HOOD_ID, MotorType.kBrushless);
    private final SparkMaxConfig config = new SparkMaxConfig();

    public HoodIOSpark(LogFieldsTable fieldsTable) {
        super(fieldsTable);
        config.idleMode(IdleMode.kBrake);
        config.inverted(true);
        config.encoder.positionConversionFactor(1.0);
        setCurrentLimit(CURRENT_LIMIT);
        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    protected Current getCurrent() {
        return Amps.of(motor.getOutputCurrent());
    }

    @Override
    protected Angle getAngle() {
        return Rotations.of(motor.getEncoder().getPosition()).div(GEAR_RATIO);
    }

    @Override
    public void setCurrentLimit(Current newCurrentLimit) {
        config.smartCurrentLimit((int) newCurrentLimit.in(Amps));
        motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }

    @Override
    public void setVoltage(Voltage voltage) {
        motor.setVoltage(voltage);
    }
}
