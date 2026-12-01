package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.hood.HoodConstants.CURRENT_LIMIT;
import static frc.robot.subsystems.hood.HoodConstants.HOMING_CURRENT_LIMIT;
import static frc.robot.subsystems.hood.HoodConstants.MAX_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.MIN_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.REACH_ANGLE_THRESHOLD;
import static frc.robot.subsystems.hood.HoodConstants.STUCK_DEBOUNCE_TIME;
import static frc.robot.subsystems.hood.HoodConstants.VELOCITY_STUCK_THRESHOLD;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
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

    private final RotationalSensorHelper angle = new RotationalSensorHelper(Degrees.zero());
    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);
    private final Bounds<AngleUnit, Angle> angleBounds = new Bounds<>(MIN_ANGLE, MAX_ANGLE);

    private Voltage desiredVoltage = Volts.zero();
    private Angle desiredAngle = Degrees.zero();

    protected boolean calibrated = false;

    private final Debouncer isStuckDebouncer = new Debouncer(STUCK_DEBOUNCE_TIME.in(Seconds));

    public Hood() {
        io.setCurrentLimit(HOMING_CURRENT_LIMIT);
    }

    @Override
    public void periodic() {
        if (isStuck() && !calibrated) {
            angle.resetAngle(MAX_ANGLE);
            io.setCurrentLimit(CURRENT_LIMIT);
            calibrated = true;
        }
        angle.update(io.angle.get());
        fieldsTable.recordOutput("Angle", getAngle());
        fieldsTable.recordOutput("Velocity", getVelocity());
        fieldsTable.recordOutput("Is Moving", isMoving());
        fieldsTable.recordOutput("Want To Move", wantToMove());
        fieldsTable.recordOutput("isStuck", isStuck());
        fieldsTable.recordOutput("Desired Voltage", desiredVoltage);
        fieldsTable.recordOutput("Desired Angle", desiredAngle);
        fieldsTable.recordOutput("Current Command",
            getCurrentCommand() != null? getCurrentCommand().getName() : "None");
    }

    public Angle getAngle() {
        return angle.getAngle();
    }

    public AngularVelocity getVelocity() {
        return angle.getVelocity();
    }

    public Bounds<AngleUnit, Angle> getAngleBounds() {
        return angleBounds;
    }

    public boolean isAtAngle(Angle targetAngle) {
        return targetAngle.isNear(getAngle(), REACH_ANGLE_THRESHOLD);
    }

    private boolean wantToMove() {
        return desiredVoltage.abs(Volts) > 0 || (angleBounds.contains(desiredAngle) && !isAtAngle(desiredAngle));
    }

    private boolean isMoving() {
        return !getVelocity().isNear(RPM.zero(), VELOCITY_STUCK_THRESHOLD);
    }

    public boolean isStuck() {
        return isStuckDebouncer.calculate(wantToMove() && !isMoving());
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.wrap(voltage);
        if (!angleBounds.contains(getAngle())) voltage = Volts.zero();
        io.setOpenLoopVoltage(voltage);
        desiredVoltage = voltage;
        desiredAngle = Degrees.zero();
    }

    public void setAngle(Angle angle) {
        angle = angleBounds.wrap(angle);
        if (!angleBounds.contains(getAngle())) angle = Degrees.zero();
        else io.setAngle(angle);
        desiredAngle = angle;
        desiredVoltage = Volts.zero();
    }

    protected void setCurrentLimit(Current newCurrentLimit) {
        io.setCurrentLimit(newCurrentLimit);
    }

    public void coast() {
        io.coast();
    }

    public void stop() {
        io.setOpenLoopVoltage(Volts.zero());
        desiredVoltage = Volts.zero();
    }
}
