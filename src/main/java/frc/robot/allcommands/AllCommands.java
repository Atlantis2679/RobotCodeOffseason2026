package frc.robot.allcommands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.allcommands.AllCommandsConstants.*;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelCommands;
import frc.robot.subsystems.flywheel.FlywheelConstants;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodCommands;
import frc.robot.subsystems.index.Index;
import frc.robot.subsystems.index.IndexCommands;
import frc.robot.subsystems.index.IndexConstants;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerCommands;
import frc.robot.subsystems.roller.RollerConstants;
import frc.robot.subsystems.slaptake.Slaptake;
import frc.robot.subsystems.slaptake.SlaptakeCommands;
import frc.robot.utils.CommandsUtils;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class AllCommands {
    private final Flywheel flywheel;
    private final Index index;
    private final Slaptake slaptake;
    private final Roller roller;
    private final Hood hood;

    private final FlywheelCommands flywheelCMDS;
    private final IndexCommands indexCMDs;
    private final SlaptakeCommands slaptakeCMDs;
    private final RollerCommands rollerCMDs;
    private final HoodCommands hoodCMDs;

    public AllCommands(Flywheel flywheel, Index index, Slaptake slaptake, Roller roller, Hood hood) {
        this.flywheel = flywheel;
        this.index = index;
        this.slaptake = slaptake;
        this.roller = roller;
        this.hood = hood;

        flywheelCMDS = new FlywheelCommands(flywheel);
        indexCMDs = new IndexCommands(index);
        slaptakeCMDs = new SlaptakeCommands(slaptake);
        rollerCMDs = new RollerCommands(roller);
        hoodCMDs = new HoodCommands(hood);

        TunablesManager.add("TunableShoot", tunableShoot().fullTunable());
    }

    public Command intake() {
        return openSlaptake().alongWith(rollerCMDs.spin(ROLLER_VOLTAGE)).withName("Intake");
    }

    public Command stopIntake() {
        return Commands.idle(roller, slaptake).withName("Stop Intake");
    }

    public Command hoodFollow(Supplier<Angle> angleSupplier) {
        return hoodCMDs.reachAngle(angleSupplier);
    }

    public Command openSlaptake() {
        return slaptakeCMDs.open().withName("Open Slaptake");
    }

    public Command closeSlptake() {
        return slaptakeCMDs.close().withName("Close Slaptake");
    }

    public Command rehomeHood() {
        return hoodCMDs.rehoming();
    }

    public Command shootSetpoint(DoubleSupplier indexPercentage, DoubleSupplier rollerPercentage,
        BooleanSupplier slaptakeOverride, BooleanSupplier slaptakeOverrideClose) {
        return shoot(() -> SETPOINT_VELOCITY, () -> SETPOINT_ANGLE, indexPercentage, rollerPercentage, slaptakeOverride, slaptakeOverrideClose);
    }

    public Command manualIndex(DoubleSupplier percentageVoltage) {
        return indexCMDs.manualController(percentageVoltage);
    }

    public Command manualRoller(DoubleSupplier percentageVoltage) {
        return rollerCMDs.manualController(percentageVoltage);
    }

    public Command manualFlywheel(DoubleSupplier percentageVoltage) {
        return flywheelCMDS.manualController(percentageVoltage);
    }

    public Command getReadyToShoot(Supplier<AngularVelocity> flywheelVelocity, Supplier<Angle> hoodAngle) {
        return Commands.parallel(
            flywheelCMDS.reachVelocity(flywheelVelocity),
            hoodCMDs.reachAngle(hoodAngle)
        ).withName("getReadyToShoot");
    }

    private Command shotWithParams(Supplier<AngularVelocity> flywheelVelocity, Supplier<Angle> hoodAngle,
        Supplier<Voltage> indexVoltage, Supplier<Voltage> rollerVoltage,
        Supplier<Time> slaptakeOpenTime, Supplier<Time> slaptakeCloseTime, BooleanSupplier slaptakeOverride, BooleanSupplier slaptakeOverrideClose) {
        BooleanSupplier ready = new Trigger(
            () -> flywheel.isAtVelocity(flywheelVelocity.get()) && hood.isAtAngle(hoodAngle.get()))
            .debounce(0.15, DebounceType.kFalling);
        return Commands.parallel(
            getReadyToShoot(flywheelVelocity, hoodAngle),
            indexCMDs.spin(INDEX_BACKWARDS_VOLTAGE).withTimeout(Seconds.of(0.25)).andThen(
                CommandsUtils.dynamicSwitchBetweenCommands(
                    ready,
                    Commands.parallel(
                        indexCMDs.spin(indexVoltage),
                        CommandsUtils.dynamicSwitchBetweenCommands(
                            slaptakeOverride,
                            CommandsUtils.dynamicSwitchBetweenCommands(slaptakeOverrideClose, slaptakeCMDs.close(), slaptakeCMDs.open()),
                            Commands.repeatingSequence(
                                slaptakeCMDs.close().withTimeout(slaptakeCloseTime.get()),
                                slaptakeCMDs.open().withTimeout(slaptakeOpenTime.get()))
                        ),
                        rollerCMDs.spin(rollerVoltage)),
                    indexCMDs.spin(INDEX_BACKWARDS_VOLTAGE)))
        ).withName("Shoot");
    }

    public Command shoot(Supplier<AngularVelocity> flywheelVelocity, Supplier<Angle> hoodAngle,
        DoubleSupplier indexPercentage, DoubleSupplier rollerPercentage,
        BooleanSupplier slaptakeOverride, BooleanSupplier slaptakeOverrideClose) {
        return shotWithParams(
            flywheelVelocity,
            hoodAngle,
            () -> indexPercentage.getAsDouble() > 0 ? IndexConstants.MAX_VOLTAGE.times(indexPercentage.getAsDouble())  : INDEX_VOLTAGE,
            () -> rollerPercentage.getAsDouble() > 0 ? RollerConstants.MAX_VOLTAGE.times(rollerPercentage.getAsDouble())  : ROLLER_VOLTAGE,
            () -> SLAPTAKE_OPEN_TIME_SHOOT,
            () -> SLAPTAKE_CLOSE_TIME_SHOOT,
            slaptakeOverride,
            slaptakeOverrideClose
        );
    }

    public Command delivery(DoubleSupplier indexPercentage, DoubleSupplier rollerPercentage, BooleanSupplier slaptakeOverride, BooleanSupplier slaptakeOverrideClose) {
        return shoot(() -> FlywheelConstants.MAX_VELOCITY, () -> Degrees.of(45), indexPercentage, rollerPercentage, slaptakeOverride, slaptakeOverrideClose).withName("delivery");
    }
    
    public TunableCommand tunableShoot() {
        return TunableCommand.wrap((tunablesTable) -> {
            DoubleHolder velocityHolder = tunablesTable.addNumber("Velocity RPM", 0.0);
            DoubleHolder hoodAngleHolder = tunablesTable.addNumber("Angle Degrees", 0.0);
            DoubleHolder indexVoltageHolder = tunablesTable.addNumber("Index Voltage (Volts)", INDEX_VOLTAGE.in(Volts));
            DoubleHolder rollerVoltageHolder = tunablesTable.addNumber("Roller Voltage (Volts)", ROLLER_VOLTAGE.in(Volts));
            DoubleHolder slaptakeOpenTime = tunablesTable.addNumber("Slaptake Open Time (Sec)", 1.0);
            DoubleHolder slaptakeCloseTime = tunablesTable.addNumber("Slaptake Close Time (Sec)", 1.0);
            return shotWithParams(
                () -> RPM.of(velocityHolder.get()),
                () -> Degrees.of(hoodAngleHolder.get()),
                () -> Volts.of(indexVoltageHolder.get()),
                () -> Volts.of(rollerVoltageHolder.get()),
                () -> Seconds.of(slaptakeOpenTime.get()),
                () -> Seconds.of(slaptakeCloseTime.get()),
                () -> false,
                () -> false
            ).withName("tunableShoot");
        });
    }

    public Command stopAll() {
        return Commands.parallel(
            flywheel.run(flywheel::stop),
            index.run(index::stop),
            slaptake.run(slaptake::stop),
            roller.run(roller::stop),
            hood.run(hood::stop)
        ).withName("stopAll");
    }
}
