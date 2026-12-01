package frc.robot.subsystems.index.io;

import java.util.function.Supplier;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.IOBase;
import team2679.atlantiskit.logfields.LogFieldsTable;

public abstract class IndexIO extends IOBase{
    public Supplier<Current> current = fields.addMeasure("current", this::getCurrent, Units.Amps.zero());

    public IndexIO(LogFieldsTable fieldsTable) {
        super(fieldsTable);
    }

    protected abstract Current getCurrent();

    public abstract void setVoltage(Voltage volt);
}
