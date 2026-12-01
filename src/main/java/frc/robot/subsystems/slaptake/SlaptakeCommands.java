package frc.robot.subsystems.slaptake;

import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.CLOSE_ANGLE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.CLOSE_VOLTAGE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.MAX_VOLTAGE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.OPEN_ANGLE;
import static frc.robot.subsystems.slaptake.SlaptakeConstants.OPEN_VOLTAGE;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class SlaptakeCommands {
    private Slaptake slaptake;

    public SlaptakeCommands(Slaptake slaptake){
        this.slaptake = slaptake;
        TunablesManager.add("TunableSetVoltages/SlaptakeSetVoltage", tunableSetVoltage().fullTunable());
        TunablesManager.add(slaptake.getName() + "/Open", open());
        TunablesManager.add(slaptake.getName() + "/Close", close());
    }

    public Command runWithVoltage(Supplier<Voltage> voltage) {
        return slaptake.run(() -> slaptake.setVoltage(voltage.get()))
            .finallyDo(slaptake::stop).withName("setVoltage");
    }

    public Command runWithVoltage(Voltage voltage) {
        return runWithVoltage(() -> voltage);
    }

    public Command open() {
        return runWithVoltage(OPEN_VOLTAGE).until(() -> slaptake.isAtAngle(OPEN_ANGLE)).repeatedly().withName("open");
    }
    
    public Command close() {
        return runWithVoltage(CLOSE_VOLTAGE).until(() -> slaptake.isAtAngle(CLOSE_ANGLE)).repeatedly().withName("close");
    }

    private TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = new DoubleHolder(0);
            tunablesTable.addNumber("Voltage (Volts)", voltage::get, voltage::set);
            return runWithVoltage(() -> Volts.of(voltage.get()));
        });
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return slaptake.run(() -> {
            slaptake.setVoltage(MAX_VOLTAGE.times(percentageVoltage.getAsDouble()));
        }).finallyDo(slaptake::stop).withName("manualController");
    }
}
