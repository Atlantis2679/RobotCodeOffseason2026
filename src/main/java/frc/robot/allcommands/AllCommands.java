package frc.robot.allcommands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.subsystems.flywheel.Flywheel;
import frc.robot.subsystems.flywheel.FlywheelCommands;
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

    private final FlywheelCommands flywheelCMDS;
    private final IndexCommands indexCMDs;
    private final SlaptakeCommands slaptakeCMDs;
    private final RollerCommands rollerCMDs;

    public AllCommands(Flywheel flywheel, Index index, Slaptake slaptake, Roller roller) {
        this.flywheel = flywheel;
        this.index = index;
        this.slaptake = slaptake;
        this.roller = roller; 

        flywheelCMDS = new FlywheelCommands(flywheel);
        indexCMDs = new IndexCommands(index);
        slaptakeCMDs = new SlaptakeCommands(slaptake);
        rollerCMDs = new RollerCommands(roller);
    }

    // public Command intake() {
        
    // }

    public Command manualController(DoubleSupplier flywheelSpeed,
        DoubleSupplier indexSpeed, DoubleSupplier slaptakeSpeed, DoubleSupplier rollerSpeed) {
            return Commands.parallel(
                flywheelCMDS.manualController(flywheelSpeed),
                indexCMDs.manualController(indexSpeed),
                slaptakeCMDs.manualController(slaptakeSpeed),
                rollerCMDs.manualController(rollerSpeed)
            ).withName("manualController");
    }

    public Command stopAll() {
        return Commands.parallel(
            flywheel.run(flywheel::stop),
            index.run(index::stop),
            slaptake.run(slaptake::stop),
            roller.run(roller::stop)
        ).withName("stopAll");
    }
}
