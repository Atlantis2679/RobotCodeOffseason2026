package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.hood.HoodConstants.ENCODER_OFFSET;
import static frc.robot.subsystems.hood.HoodConstants.MAX_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.MIN_ANGLE;

import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.hood.io.HoodIO;
import frc.robot.subsystems.hood.io.HoodIOSim;
import frc.robot.subsystems.hood.io.HoodIOTalonFX;
import frc.robot.utils.MathUtils.Bounds;
import frc.robot.utils.RotationalSensorHelper;
import team2679.atlantiskit.logfields.LogFieldsTable;

public class Hood extends SubsystemBase {
    private final LogFieldsTable fieldsTable = new LogFieldsTable(getName());
    private final HoodIO io = Robot.isReal() ? new HoodIOTalonFX(fieldsTable) : new HoodIOSim(fieldsTable);

    private final RotationalSensorHelper rotationalSensorHelper = new RotationalSensorHelper(Degrees.zero(), ENCODER_OFFSET);
    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);
    private final Bounds<AngleUnit, Angle> angleBounds = new Bounds<>(MIN_ANGLE, MAX_ANGLE);

    private Voltage desiredVoltage = Volts.zero();
    private Angle desiredAngle = Degrees.zero();

    public Hood() {}

    @Override
    public void periodic() {
        rotationalSensorHelper.update(io.angle.get());
        fieldsTable.recordOutput("Angle", getAngle());
        fieldsTable.recordOutput("Velocity", getVelocity());
        fieldsTable.recordOutput("Desired Voltage", desiredVoltage);
        fieldsTable.recordOutput("Desired Angle", desiredAngle);
        fieldsTable.recordOutput("Current Command",
            getCurrentCommand() != null? getCurrentCommand().getName() : "None");
    }

    public Angle getAngle() {
        return rotationalSensorHelper.getAngle();
    }

    public AngularVelocity getVelocity() {
        return rotationalSensorHelper.getVelocity();
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.wrap(voltage);
        io.setOpenLoopVoltage(voltage);
        desiredVoltage = voltage;
        desiredAngle = Degrees.zero();
    }

    public void setAngle(Angle angle) {
        angle = angleBounds.wrap(angle);
        io.setAngle(angle);
        desiredAngle = angle;
        desiredVoltage = Volts.zero();
    }

    public void stop() {
        io.setOpenLoopVoltage(Volts.zero());
        desiredVoltage = Volts.zero();
    }
}
