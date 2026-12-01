package frc.robot.allcommands;

import static frc.robot.allcommands.AllCommandsConstants.*;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelCommands;
import frc.robot.subsystems.hood.Hood;
import frc.robot.subsystems.hood.HoodCommands;
import frc.robot.subsystems.index.Index;
import frc.robot.subsystems.index.IndexCommands;
import frc.robot.subsystems.roller.Roller;
import frc.robot.subsystems.roller.RollerCommands;
import frc.robot.subsystems.slaptake.Slaptake;
import frc.robot.subsystems.slaptake.SlaptakeCommands;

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
    }

    public Command intake() {
        return openSlaptake().alongWith(rollerCMDs.spin(ROLLER_VOLTAGE)).withName("Intake");
    }

    public Command hoodFollow(Supplier<Angle> angleSupplier) {
        return hoodCMDs.reachAngle(angleSupplier);
    }

    public Command openSlaptake() {
        return slaptakeCMDs.runWithVoltage(SLAPTAKE_OPEN_VOLTAGE).withName("Open Slaptake");
    }

    public Command closeSlptake() {
        return slaptakeCMDs.runWithVoltage(SLAPTAKE_CLOSE_VOLTAGE).withName("Close Slaptake");
    }

    public Command manualController(DoubleSupplier flywheelSpeed, DoubleSupplier indexSpeed,
        DoubleSupplier slaptakeSpeed, DoubleSupplier rollerSpeed, DoubleSupplier hoodSpeed) {
            return Commands.parallel(
                flywheelCMDS.manualController(flywheelSpeed),
                indexCMDs.manualController(indexSpeed),
                slaptakeCMDs.manualController(slaptakeSpeed),
                rollerCMDs.manualController(rollerSpeed),
                hoodCMDs.manualController(hoodSpeed)
            ).withName("manualController");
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
