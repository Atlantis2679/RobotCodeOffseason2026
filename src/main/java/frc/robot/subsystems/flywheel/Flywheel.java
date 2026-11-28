package frc.robot.subsystems.flywheel;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.flywheel.FlywheelConstants.MAX_VELOCITY;
import static frc.robot.subsystems.flywheel.FlywheelConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.flywheel.FlywheelConstants.VELOCITY_TOLERANCE;

import edu.wpi.first.units.AngularVelocityUnit;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.flywheel.io.FlywheelIO;
import frc.robot.subsystems.flywheel.io.FlywheelIOSim;
import frc.robot.subsystems.flywheel.io.FlywheelIOTalonFX;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class Flywheel extends SubsystemBase {
    private final LogFieldsTable logFieldsTable = new LogFieldsTable(getName());
    private final FlywheelIO io = Robot.isReal()? new FlywheelIOTalonFX(logFieldsTable) : new FlywheelIOSim(logFieldsTable);

    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<VoltageUnit, Voltage>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);
    private final Bounds<AngularVelocityUnit, AngularVelocity> velocityBounds =
        new Bounds<AngularVelocityUnit, AngularVelocity>(RPM.zero(), MAX_VELOCITY);

    private Voltage desiredVoltage = Volts.zero();
    private AngularVelocity desiredVelocity = RPM.zero(); 

    public Flywheel() {}

    @Override
    public void periodic() {
        logFieldsTable.recordOutput("Desired Voltage", desiredVoltage);
        logFieldsTable.recordOutput("Desired Velocity", desiredVelocity);
        logFieldsTable.recordOutput("Current Command",
            getCurrentCommand() != null? getCurrentCommand().getName() : "None");
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.clamp(voltage);
        io.setOpenLoopVoltage(voltage);
        desiredVoltage = voltage;
        desiredVelocity = RPM.zero();
    }

    public void stop() {
        setVoltage(Volts.zero());
    }

    public void setVelocity(AngularVelocity velocity) {
        velocity = velocityBounds.clamp(velocity);
        io.setVelocity(velocity);
        desiredVelocity = velocity;
        desiredVoltage = Volts.zero();
    }

    public AngularVelocity getVelocity() {
        return io.velocity.get();
    }

    public boolean isAtVelocity(AngularVelocity setpoint) {
        return getVelocity().isNear(setpoint, VELOCITY_TOLERANCE);
    }
}
