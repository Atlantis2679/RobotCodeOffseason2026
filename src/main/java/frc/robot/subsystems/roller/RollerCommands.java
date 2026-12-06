package frc.robot.subsystems.roller;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.roller.RollerConstants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class RollerCommands {
    private final Roller roller;

    public RollerCommands(Roller roller){
        this.roller = roller;
        TunablesManager.add("TunableSetVoltages/RollerSetVoltage", tunableSetVoltage().fullTunable());
    }

    public Command spin(Supplier<Voltage> voltage) {
        return roller.run(() -> roller.setVoltage(voltage.get())).finallyDo(roller::stop).withName("spin");
    }

    public Command spin(Voltage voltage) {
        return spin(() -> voltage);
    }

    private TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = new DoubleHolder(0);
            tunablesTable.addNumber("Voltage (Volts)", voltage::get, voltage::set);
            return spin(() -> Volts.of(voltage.get())).withName("tunableSetVoltage");
        });
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return spin(() -> MAX_VOLTAGE.times(percentageVoltage.getAsDouble())).withName("manualController");
    }
}
