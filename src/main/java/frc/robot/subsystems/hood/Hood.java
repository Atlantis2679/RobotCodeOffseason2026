package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.hood.HoodConstants.CURRENT_LIMIT;
import static frc.robot.subsystems.hood.HoodConstants.ENCODER_OFFSET;
import static frc.robot.subsystems.hood.HoodConstants.HOMING_CURRENT_LIMIT;
import static frc.robot.subsystems.hood.HoodConstants.MAX_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.MIN_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.REACH_ANGLE_THRESHOLD;
import static frc.robot.subsystems.hood.HoodConstants.STUCK_DEBOUNCE_TIME;
import static frc.robot.subsystems.hood.HoodConstants.VELOCITY_STUCK_THRESHOLD;
import static frc.robot.subsystems.hood.HoodConstants.kD;
import static frc.robot.subsystems.hood.HoodConstants.kI;
import static frc.robot.subsystems.hood.HoodConstants.kP;

import edu.wpi.first.math.controller.PIDController;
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
import frc.robot.subsystems.hood.io.HoodIOSpark;
import frc.robot.utils.MathUtils.Bounds;
import frc.robot.utils.RotationalSensorHelper;
import team2679.atlantiskit.logfields.LogFieldsTable;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.valueholders.ValueHolder;

public class Hood extends SubsystemBase implements Tunable {
    private final LogFieldsTable fieldsTable = new LogFieldsTable(getName());
    private final HoodIO io = Robot.isReal() ? new HoodIOSpark(fieldsTable) : new HoodIOSim(fieldsTable);

    private final RotationalSensorHelper angleHelper = new RotationalSensorHelper(Degrees.zero(), ENCODER_OFFSET);
    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);
    private final Bounds<AngleUnit, Angle> angleBounds = new Bounds<>(MIN_ANGLE, MAX_ANGLE);

    private final PIDController pidController = new PIDController(kP, kI, kD);    

    private final Debouncer isStuckDebouncer = new Debouncer(STUCK_DEBOUNCE_TIME.in(Seconds));

    private ValueHolder<Current> homingCurrentLimit = new ValueHolder<>(HOMING_CURRENT_LIMIT);
    private ValueHolder<Current> currentLimit = new ValueHolder<>(CURRENT_LIMIT);

    private Voltage desiredVoltage = Volts.zero();
    private Angle desiredAngle = Degrees.zero();

    private boolean calibrated = false;

    public Hood() {
        io.setCurrentLimit(HOMING_CURRENT_LIMIT);
        TunablesManager.add("Hood", (Tunable) this);
    }

    @Override
    public void periodic() {
        if (isStuck() && !calibrated) {
            angleHelper.resetAngle(MIN_ANGLE);
            io.setCurrentLimit(currentLimit.get());
            calibrated = true;
        }
        angleHelper.update(io.angle.get());
        fieldsTable.recordOutput("Is Calibrated", isClibrated());
        fieldsTable.recordOutput("Is At Angle", isAtAngle(desiredAngle));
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
        return angleHelper.getAngle();
    }

    public AngularVelocity getVelocity() {
        return angleHelper.getVelocity();
    }

    public Bounds<AngleUnit, Angle> getAngleBounds() {
        return angleBounds;
    }

    public boolean isAtAngle(Angle targetAngle) {
        return targetAngle.isNear(getAngle(), REACH_ANGLE_THRESHOLD);
    }

    private boolean wantToMove() {
        return desiredVoltage.abs(Volts) > 0;
    }

    private boolean isMoving() {
        return !getVelocity().isNear(RPM.zero(), VELOCITY_STUCK_THRESHOLD);
    }

    public boolean isStuck() {
        return isStuckDebouncer.calculate(wantToMove() && !isMoving());
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.clamp(voltage);
        if (calibrated &&
            (getAngle().lt(angleBounds.lowerBound()) && voltage.lt(Volts.zero()) ||
            (getAngle().gt(angleBounds.upperBound()) && voltage.gt(Volts.zero())))
        ) voltage = Volts.zero();
        io.setVoltage(voltage);
        desiredVoltage = voltage;
    }

    public Voltage calculatePID(Angle targetAngle) {
        targetAngle = angleBounds.clamp(targetAngle);
        desiredAngle = targetAngle;
        if (isAtAngle(targetAngle)) return Volts.zero();
        Voltage voltageResult = Volts.of(pidController.calculate(getAngle().in(Rotations), targetAngle.in(Rotations)));
        fieldsTable.recordOutput("voltage result PID", voltageResult);
        return voltageResult;
    }

    public void resetCalibration() {
        this.calibrated = false;
        io.setCurrentLimit(homingCurrentLimit.get());
    }

    public boolean isClibrated() {
        return calibrated;
    }

    public void stop() {
        io.setVoltage(Volts.zero());
        desiredVoltage = Volts.zero();
    }

    @Override
    public void initTunable(TunableBuilder builder) {
        // builder.addChild("Angle RotationalSensorHelper", angleHelper);
        builder.addChild("Angle Bounds", angleBounds);
        builder.addChild("Voltage Bounds", voltageBounds);
        builder.addChild("PID Controller", pidController);
        builder.addDoubleProperty("Homing Current Limit (Amps)",
            () -> homingCurrentLimit.get().in(Amps),
            (value) -> homingCurrentLimit.set(Amps.of(value)));
        builder.addDoubleProperty("Current Limit (Amps)",
            () -> currentLimit.get().in(Amps),
            (value) -> currentLimit.set(Amps.of(value)));
    }
}
