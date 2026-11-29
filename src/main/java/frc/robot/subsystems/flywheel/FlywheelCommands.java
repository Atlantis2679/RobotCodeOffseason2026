package frc.robot.subsystems.flywheel;

import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.flywheel.FlywheelConstants.MAX_VOLTAGE;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class FlywheelCommands {
    private final Flywheel flywheel;
    private final SysIdRoutine sysIdRoutine;

    public FlywheelCommands(Flywheel flywheel) {
        this.flywheel = flywheel;
        sysIdRoutine = new SysIdRoutine(
            new SysIdRoutine.Config(null, null, null,
                    (state) -> SignalLogger.writeString("state", state.toString())),
            new SysIdRoutine.Mechanism(flywheel::setVoltage, null, flywheel));
        TunablesManager.add("TunableSetVoltages/FlywheelSetVoltage", tunableSetVoltage().fullTunable());
        TunablesManager.add(flywheel.getName() + "/SysId", executeSysID());
        TunablesManager.add(flywheel.getName() + "/ReachVelocioty", tunableReachVelocity().fullTunable());
    }

    public Command reachVelocity(Supplier<AngularVelocity> velocitySupplier) {
        return flywheel.run(() -> flywheel.setVelocity(velocitySupplier.get()))
            .finallyDo(flywheel::stop).withName("reachVelocity");
    }

    public TunableCommand tunableReachVelocity() {
        return TunableCommand.wrap((tunableTable) -> {
            DoubleHolder velocityRPM = new DoubleHolder(0);
            tunableTable.addNumber("Velocity RPM", velocityRPM::get, velocityRPM::set);
            return reachVelocity(() -> RPM.of(velocityRPM.get()));
        });
    }

    public Command manualController(DoubleSupplier percentageVoltage) {
        return flywheel.run(() -> {
            flywheel.setVoltage(MAX_VOLTAGE.times(percentageVoltage.getAsDouble()));
        }).finallyDo(flywheel::stop).withName("manualController");
    }

    private Command executeSysID() {
        return Commands.sequence(
            Commands.runOnce(() -> SignalLogger.start()),
            flywheel.runOnce(flywheel::stop),
            Commands.waitUntil(() -> flywheel.isAtVelocity(RPM.zero())),
            sysIdRoutine.quasistatic(SysIdRoutine.Direction.kForward),
            Commands.waitUntil(() -> flywheel.isAtVelocity(RPM.zero())),
            sysIdRoutine.quasistatic(SysIdRoutine.Direction.kReverse),
            Commands.waitUntil(() -> flywheel.isAtVelocity(RPM.zero())),
            sysIdRoutine.dynamic(SysIdRoutine.Direction.kForward),
            Commands.waitUntil(() -> flywheel.isAtVelocity(RPM.zero())),
            sysIdRoutine.dynamic(SysIdRoutine.Direction.kReverse),
            Commands.waitUntil(() -> flywheel.isAtVelocity(RPM.zero()))
        ).finallyDo(SignalLogger::stop).withName("sysID");
    }

    private TunableCommand tunableSetVoltage() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder voltage = tunablesTable.addNumber("voltage", 0.0);
            return flywheel.run(() -> flywheel.setVoltage(Volts.of(voltage.get()))).finallyDo(flywheel::stop)
                    .withName("tunableSetVoltage");
        });
    }
}
