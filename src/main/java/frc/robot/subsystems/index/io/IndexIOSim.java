package frc.robot.subsystems.index.io;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class IndexIOSim extends IndexIO {
    public IndexIOSim(LogFieldsTable fieldsTable){
        super(fieldsTable);
    }

    @Override
    protected Current getCurrent() {
        return Units.Amps.zero();
    }

    @Override
    public void setVoltage(Voltage volt) {}
}
