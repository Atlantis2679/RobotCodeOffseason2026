package frc.robot.subsystems.hood;

import static frc.robot.subsystems.hood.HoodConstants.MAX_VOLTAGE;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;

public class HoodCommands {
    private final Hood hood;

    public HoodCommands(Hood hood) {
        this.hood = hood;
    }

    public Command reachAngle(Supplier<Angle> angleSupplier) {
        return hood.run(() -> hood.setAngle(angleSupplier.get()))
            .finallyDo(hood::stop).withName("reachAngle");
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return hood.run(() -> hood.setVoltage(MAX_VOLTAGE.times(percentageVoltage.getAsDouble())))
            .finallyDo(hood::stop).withName("manualController");
    }
}
