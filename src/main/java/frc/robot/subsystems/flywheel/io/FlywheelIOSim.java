package frc.robot.subsystems.flywheel.io;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class FlywheelIOSim extends FlywheelIO {
    public FlywheelIOSim(LogFieldsTable fieldsTable) {
        super(fieldsTable);
    }

    @Override
    protected Current[] getCurrents() {
        return new Current[0];
    }

    @Override
    protected AngularVelocity getVelocity() {
        return Units.RPM.zero();
    }
    
    @Override
    protected Angle getAngle() {
        return Units.Rotations.zero();
    }

    @Override
    public void setVelocity(AngularVelocity velocity) {}

    @Override
    public void setOpenLoopVoltage(Voltage voltage) {}

}
