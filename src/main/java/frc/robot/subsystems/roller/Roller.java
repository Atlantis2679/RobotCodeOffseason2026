package frc.robot.subsystems.roller;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.roller.io.RollerIO;
import frc.robot.subsystems.roller.io.RollerIOSim;
import frc.robot.subsystems.roller.io.RollerIOTalonFX;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.logfields.LogFieldsTable;
import static frc.robot.subsystems.roller.RollerConstants.*;

public class Roller extends SubsystemBase {
    private final LogFieldsTable fieldTable = new LogFieldsTable("Roller");
    private final RollerIO io = Robot.isReal() ? new RollerIOTalonFX(fieldTable) : new RollerIOSim(fieldTable);

    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);

    private Voltage desiredVoltage = Volts.zero();

    public Roller() {}

    @Override
    public void periodic() {
        fieldTable.recordOutput("Desired Voltage", desiredVoltage);
        fieldTable.recordOutput("Current Command",
            getCurrentCommand() != null? getCurrentCommand().getName() : "None");
    }

    public void stop() {
        setVoltage(Volts.zero());
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.clamp(voltage);
        io.setVoltage(voltage);
        desiredVoltage = voltage;
    }

    public Current getCurrent() {
        return io.current.get();
    }
}
