package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.hood.HoodConstants.HOMING_VOLTAGE;
import static frc.robot.subsystems.hood.HoodConstants.MAX_VOLTAGE;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.utils.MathUtils;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class HoodCommands {
    private final Hood hood;

    public HoodCommands(Hood hood) {
        this.hood = hood;
        TunablesManager.add("TunableSetVoltages/HoodSetVoltage", tunableSetVoltage().fullTunable());
        TunablesManager.add("Hood/Cosine Follower", cosineWaveFollower().fullTunable());
        TunablesManager.add("Hood/Tunable Homing", tunableHoming().fullTunable());
        TunablesManager.add("Hood/Tunable ReachAngle", tunableGoToAngle().fullTunable());
    }

    public Command reachAngle(Supplier<Angle> angleSupplier) {
        return homing().andThen(hood.run(
            () -> hood.setVoltage(hood.calculatePID(angleSupplier.get()))))
            .finallyDo(hood::stop).withName("reachAngle");
    }

    private TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = tunablesTable.addNumber("Voltage (Volt)", 0.0);
            return hood.run(() -> hood.setVoltage(Volts.of(voltage.get()))).finallyDo(hood::stop)
                    .withName("Tunable Set Voltage");
        });
    }

    public TunableCommand tunableGoToAngle(){
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder angle = tunablesTable.addNumber("Angle (Deg)", 0.0);
            return reachAngle(() -> Degrees.of(angle.get())).finallyDo(hood::stop)
                .withName("Tunable Go To Angle");
        });
    }

    public Command homing() {
        return hood.run(() -> hood.setVoltage(HOMING_VOLTAGE)).onlyWhile(() -> !hood.isClibrated())
                .finallyDo(hood::stop).withName("Homing");
    }

    public Command rehoming() {
        return Commands.sequence(
            hood.runOnce(() -> hood.resetCalibration()),
            homing()
        ).withName("Rehoming");
    }

    public TunableCommand tunableHoming() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = tunablesTable.addNumber("Homing Voltage (Volts)", HOMING_VOLTAGE.in(Volts));
            return Commands.sequence(
                hood.runOnce(() -> hood.resetCalibration()),
                hood.run(() -> hood.setVoltage(Volts.of(voltage.get())))
                    .onlyWhile(() -> !hood.isClibrated())
            ).finallyDo(hood::stop).withName("Tunable Homing");
        });
    }

    public TunableCommand cosineWaveFollower() {
        return TunableCommand.wrap((tunablesTable) -> {
            Bounds<AngleUnit, Angle> hoodAngleBounds = hood.getAngleBounds();
            MathUtils.CosineWaveFollower cosineWaveFollower = new MathUtils.CosineWaveFollower(
                hoodAngleBounds.lowerBound().in(Degrees), hoodAngleBounds.upperBound().in(Degrees));
            tunablesTable.addChild("Cosine wave follower", cosineWaveFollower);
            return hood.run(() -> {
                Angle angle = Degrees.of(cosineWaveFollower.getNext());
                hood.setVoltage(hood.calculatePID(angle));
            });
        });
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return hood.run(() -> hood.setVoltage(MAX_VOLTAGE.times(percentageVoltage.getAsDouble())))
            .finallyDo(hood::stop).withName("manualController");
    }
}
