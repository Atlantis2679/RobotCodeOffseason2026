package frc.robot.subsystems.index;

import static frc.robot.subsystems.index.IndexConstants.MAX_VOLTAGE;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.index.io.IndexIO;
import frc.robot.subsystems.index.io.IndexIOSim;
import frc.robot.subsystems.index.io.IndexIOTalonFX;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class Index extends SubsystemBase {
    private final LogFieldsTable fieldsTable = new LogFieldsTable(getName());
    private final IndexIO io = Robot.isReal()? new IndexIOTalonFX(fieldsTable) : new IndexIOSim(fieldsTable);

    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);

    public Index() {}

    public void periodic() {
        fieldsTable.recordOutput("Current Command",
            getCurrentCommand() != null? getCurrentCommand().getName() : "None");
    }

    public void stop() {
        io.setVoltage(Units.Volts.zero());
    }

    public void setVoltage(Voltage voltage) {
        fieldsTable.recordOutput("Motor Desired Voltage", voltage);
        voltage = voltageBounds.clamp(voltage);
        io.setVoltage(voltage);
    }

    public Current getCurrent() {
        return io.current.get();
    }
}
