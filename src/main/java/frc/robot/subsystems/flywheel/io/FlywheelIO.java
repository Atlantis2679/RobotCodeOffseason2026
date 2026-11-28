package frc.robot.subsystems.flywheel.io;

import java.util.Arrays;
import java.util.function.Supplier;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import team2679.atlantiskit.logfields.IOBase;
import team2679.atlantiskit.logfields.LogFieldsTable;

public abstract class FlywheelIO extends IOBase {
    public Supplier<Current[]> currents = fields.add("currents", this::getCurrents, 
        (t, key, def) -> Arrays.stream(t.get(key, Arrays.stream(def).mapToDouble(d -> d.in(Units.Amps)).toArray()))
                .mapToObj(Units.Amps::of).toArray(Current[]::new),
        (t, key, v) -> t.put(key, Arrays.stream(v).mapToDouble(d -> d.in(Units.Amps)).toArray()),
        new Current[0]);
    public Supplier<AngularVelocity> velocity = fields.addMeasure("velocity", this::getVelocity, Units.RotationsPerSecond.zero());
    public Supplier<Angle> angle = fields.addMeasure("angle", this::getAngle, Units.Rotations.zero());

    public FlywheelIO(LogFieldsTable fieldsTable) {
        super(fieldsTable);
    }

    protected abstract Current[] getCurrents();
    protected abstract AngularVelocity getVelocity();
    protected abstract Angle getAngle();

    public abstract void setVelocity(AngularVelocity velocity);
    public abstract void setOpenLoopVoltage(Voltage voltage);
}
