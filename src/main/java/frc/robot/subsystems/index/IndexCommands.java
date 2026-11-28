package frc.robot.subsystems.index;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.index.IndexConstants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class IndexCommands {
    private Index index;

    public IndexCommands(Index index){
        this.index = index;
        TunablesManager.add("TunableSetVoltages/IndexSetVoltage", tunableSetVoltage().fullTunable());
    }

    public Command spinBoth(Supplier<Voltage> feederVolt, Supplier<Voltage> hopperVolt){
        return index.run(() -> {
            index.setFeederVolt(feederVolt.get());
            index.setHopperVolt(feederVolt.get());  
        }).finallyDo(index::stop).withName("Index spin both motors");
    }

    public Command spinBoth(Voltage feederVolt, Voltage hopperVolt) {
        return spinBoth(() -> feederVolt, () -> hopperVolt);
    }

    public Command manualController(DoubleSupplier feederSpeed, DoubleSupplier hopperSpeed){
        return spinBoth(() -> MAX_FEEDER_VOLT.times(feederSpeed.getAsDouble()),
                        () -> MAX_HOPPER_VOLT.times(hopperSpeed.getAsDouble()))
                .withName("manual index controller");
    }

    public TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltageFeeder = tunablesTable.addNumber("Feeder Voltage (Volts)", 0.0);
            DoubleHolder voltageHopper = tunablesTable.addNumber("Hopper Voltage (Volts)", 0.0);

            return spinBoth(Volts.of(voltageFeeder.get()),
                            Volts.of(voltageHopper.get())).withName("tunableSetVoltage");
        });
    }
}
