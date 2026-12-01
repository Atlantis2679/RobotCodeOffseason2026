package frc.robot.subsystems.hood.io;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class HoodIOSim extends HoodIO {
    public HoodIOSim(LogFieldsTable fieldsTable) {
        super(fieldsTable);
    }

    @Override
    protected Current getCurrent() {
        return Amps.zero();
    }

    @Override
    protected Angle getAngle() {
        return Degrees.zero();
    }

    @Override
    public void setCurrentLimit(Current newCurrentLimit) {}

    @Override
    public void setAngle(Angle angle) {}

    @Override
    public void setOpenLoopVoltage(Voltage voltage) {}

    @Override
    public void coast() {}
}
