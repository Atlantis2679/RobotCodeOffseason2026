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

    public Command spin(Supplier<Voltage> voltage){
        return index.run(() -> {
            index.setVoltage(voltage.get());
        }).finallyDo(index::stop).withName("Spin");
    }

    public Command spin(Voltage voltage) {
        return spin(() -> voltage);
    }

    public Command manualController(DoubleSupplier speed){
        return spin(() -> MAX_VOLTAGE.times(speed.getAsDouble())).withName("Manual Index Controller");
    }

    public TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = tunablesTable.addNumber("Voltage (Volts)", 0.0);

            return spin(() -> Volts.of(voltage.get())).withName("tunableSetVoltage");
        });
    }
}
