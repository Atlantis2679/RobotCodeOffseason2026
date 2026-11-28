package frc.robot.subsystems.slaptake;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.CLOSE_ANGLE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.OPEN_ANGLE;
import static frc.robot.Constants.ROBOT_PERIOD;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;
import team2679.atlantiskit.valueholders.ValueHolder;

public class SlaptakeCommands {
    private Slaptake slaptake;

    public SlaptakeCommands(Slaptake slaptake){
        this.slaptake = slaptake;
        TunablesManager.add("TunableSetVoltages/SlaptakeSetVoltage", tunableSetVoltage().fullTunable());
        TunablesManager.add(slaptake.getName() + "/MoveToAngle", tunableMoveToAngle().fullTunable());
    }

    public Command moveToAngle(Supplier<Angle> desiredAngle) {
        ValueHolder<TrapezoidProfile.State> referenceState = new ValueHolder<TrapezoidProfile.State>(null);
        return slaptake.runOnce(() -> {
            slaptake.resetPID();
            referenceState.set(
                new TrapezoidProfile.State(
                    slaptake.getAngle().in(Degrees),
                    slaptake.getVelocity().in(DegreesPerSecond))
            );
        }).andThen(slaptake.run(() -> {
            referenceState.set(slaptake.calculateTrapezoidProfile(
                ROBOT_PERIOD,
                referenceState.get(),
                new TrapezoidProfile.State(desiredAngle.get().in(Degrees), 0)));

            Voltage voltage = slaptake.calculateFeedForward(
                Degrees.of(referenceState.get().position),
                DegreesPerSecond.of(referenceState.get().velocity),
                true);
            
            if (slaptake.isEncoderConnected()) {
                slaptake.setVoltage(voltage);
            } else {
                slaptake.setVoltage(Volts.zero());
            }
        })).finallyDo(slaptake::stop).withName("moveToAngle");
    }

    public Command moveToAngle(Angle angle) {
        return moveToAngle(() -> angle);
    }

    public Command close() {
        return moveToAngle(CLOSE_ANGLE).withName("Close");
    }

    public Command open() {
        return moveToAngle(OPEN_ANGLE).withName("Open");
    }

    private TunableCommand tunableMoveToAngle() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder angleDegrees = new DoubleHolder(0);
            tunablesTable.addNumber("Angle (Degrees)", angleDegrees::get, angleDegrees::set);
            return moveToAngle(() -> Degrees.of(angleDegrees.get())).withName("tunableMoveToAngle");
        });
    }

    private TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = new DoubleHolder(0);
            tunablesTable.addNumber("Voltage (Volts)", voltage::get, voltage::set);
            return slaptake.run(() -> slaptake.setVoltage(Volts.of(voltage.get())))
                .finallyDo(slaptake::stop).withName("tunableSetVoltage");
        });
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return slaptake.run(() -> {
            Voltage voltage = MAX_VOLTAGE.times(percentageVoltage.getAsDouble());
            voltage = voltage.plus(slaptake.calculateFeedForward(slaptake.getAngle(), RPM.zero(), false));
            slaptake.setVoltage(voltage);
        }).finallyDo(slaptake::stop).withName("manualController");
    }
}
