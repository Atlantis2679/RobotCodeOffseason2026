package frc.robot.subsystems.slaptake;

import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.VoltageUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Robot;
import frc.robot.subsystems.slaptake.io.SlaptakeIO;
import frc.robot.subsystems.slaptake.io.SlaptakeIOTalonFX;
import frc.robot.subsystems.slaptake.io.SlaptakeIOSim;
import frc.robot.utils.MathUtils.Bounds;
import frc.robot.utils.RotationalSensorHelper;
import team2679.atlantiskit.logfields.LogFieldsTable;
import team2679.atlantiskit.periodicalerts.PeriodicAlertsGroup;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.*;

public class Slaptake extends SubsystemBase{
    private final LogFieldsTable fieldsTable = new LogFieldsTable(getName());
    private final SlaptakeIO io = Robot.isReal() ?
        new SlaptakeIOTalonFX(fieldsTable) :
        new SlaptakeIOSim(fieldsTable);
    private final RotationalSensorHelper rotationalSensorHelper = new RotationalSensorHelper(Degrees.zero(), ENCODER_OFFSET);
    private final Bounds<VoltageUnit, Voltage> voltageBounds = new Bounds<>(MAX_VOLTAGE.unaryMinus(), MAX_VOLTAGE);
    private final Debouncer encoderConnectedDebouncer = new Debouncer(ENCODER_CONNECTED_DEBOUNCE_TIME.in(Seconds));
    private Voltage desiredVoltage = Volts.zero();

    public Slaptake() {
        rotationalSensorHelper.enableContinuousWrap(new Bounds<AngleUnit,Angle>(Rotations.zero(), Rotations.one()));
        PeriodicAlertsGroup.defaultInstance.addWarningAlert(
            () -> "Slaptake encoder disconnected!",
            () -> !this.isEncoderConnected());
    }

    @Override
    public void periodic() {
        rotationalSensorHelper.update(io.angle.get());
        fieldsTable.recordOutput("Encoder Connected", isEncoderConnected());
        fieldsTable.recordOutput("Desired Voltage", desiredVoltage);
        fieldsTable.recordOutput("Angle", getAngle());
        fieldsTable.recordOutput("Velocity", getVelocity());
        fieldsTable.recordOutput("Current Command", getCurrentCommand() != null ?
            getCurrentCommand().getName() :
            "none");
    }

    public Angle getAngle() {
        return rotationalSensorHelper.getAngle();
    }

    public AngularVelocity getVelocity() {
        return rotationalSensorHelper.getVelocity();
    }

    public boolean isAtAngle(Angle target) {
        fieldsTable.recordOutput("TEST!", getAngle().isNear(target, ANGLE_TOLERANCE));
        return getAngle().isNear(target, ANGLE_TOLERANCE);
    }

    public boolean isEncoderConnected() {
        return encoderConnectedDebouncer.calculate(io.encoderConnected.getAsBoolean());
    }

    public void setVoltage(Voltage voltage) {
        voltage = voltageBounds.clamp(voltage);
        io.setVoltage(voltage);
        desiredVoltage = voltage;
    }

    public void stop() {
        setVoltage(Volts.zero());
    }
}
