package frc.robot.subsystems.hood.io;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;

import java.util.function.Supplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.IOBase;
import team2679.atlantiskit.logfields.LogFieldsTable;

public abstract class HoodIO extends IOBase {
    public final Supplier<Current> current = fields.addMeasure("current", this::getCurrent, Amps.zero());
    public final Supplier<Angle> angle = fields.addMeasure("angle", this::getAngle, Degrees.zero());

    public HoodIO(LogFieldsTable fieldsTable) {
        super(fieldsTable);
    }

    protected abstract Current getCurrent();
    protected abstract Angle getAngle();

    public abstract void setCurrentLimit(Current newCurrentLimit);
    public abstract void setAngle(Angle angle);
    public abstract void setOpenLoopVoltage(Voltage voltage);

    public abstract void coast();
}
