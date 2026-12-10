package frc.robot;

import static edu.wpi.first.units.Units.Degrees;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.auto.AutoBuilder;
// import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
// import frc.robot.allcommands.AllCommands;
// import frc.robot.shooting.ShotControl;
// import frc.robot.subsystems.flywheel.Flywheel;
// import frc.robot.subsystems.hood.Hood;
// import frc.robot.subsystems.hood.HoodConstants;
// import frc.robot.subsystems.index.Index;
import frc.robot.subsystems.poseestimation.PoseEstimator;
// import frc.robot.subsystems.roller.Roller;
// import frc.robot.subsystems.slaptake.Slaptake;
import frc.robot.subsystems.swerve.Swerve;
import frc.robot.subsystems.swerve.SwerveCommands;
import frc.robot.subsystems.swerve.SwerveConstants.PathPlanner;
import frc.robot.subsystems.vision.Vision;
// import frc.robot.utils.CommandsUtils;
import frc.robot.utils.NaturalXboxController;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class RobotContainer {
    private final Swerve swerve = new Swerve();
    // private final Slaptake slaptake = new Slaptake();
    // private final Roller roller = new Roller();
    // private final Index index = new Index();
    // private final Hood hood = new Hood();
    // private final Flywheel flywheel = new Flywheel();
    @SuppressWarnings("unused")
    private final Vision vision = new Vision();

    private final SwerveCommands swerveCommands = new SwerveCommands(swerve);
    // private final AllCommands allCommands = new AllCommands(flywheel, index, slaptake, roller, hood);

    private final PowerDistribution pdh = new PowerDistribution();
    private final NaturalXboxController driverController = new NaturalXboxController(RobotMap.Controllers.DRIVER_PORT);
    // private final NaturalXboxController operatorController = new NaturalXboxController(
    //     RobotMap.Controllers.OPERATOR_PORT);

    private static Alliance lastAlliance = Alliance.Red;

    // private final ShotControl shotControl = new ShotControl();

    private SendableChooser<Command> autoChooser = null;

    public RobotContainer() {
        pdh.setSwitchableChannel(true);
        new Trigger(RobotContainer::isRedAlliance)
            .onChange(new InstantCommand(() -> PoseEstimator.getInstance().resetYawZero())
            .ignoringDisable(true));
        TunablesManager.add("Reset Yaw", new Tunable() {
            @Override
            public void initTunable(TunableBuilder builder) {
                DoubleHolder angleToReset = new DoubleHolder(0);
                builder.addDoubleProperty("angleToResetDegrees", angleToReset::get, angleToReset::set);
                builder.addChild("Reset!", new InstantCommand(() -> {
                    PoseEstimator.getInstance().resetYaw(Rotation2d.fromDegrees(angleToReset.get()));
                }));
            }
        });
        TunablesManager.add("Reset Pose", new Tunable() {
            public void initTunable(TunableBuilder builder) {
                DoubleHolder x = new DoubleHolder(0);
                DoubleHolder y = new DoubleHolder(0);
                DoubleHolder rotation = new DoubleHolder(0);
                builder.addDoubleProperty("X", x::get, x::set);
                builder.addDoubleProperty("Y", y::get, y::set);
                builder.addDoubleProperty("Rotation", rotation::get, rotation::set);
                builder.addChild("Reset!", new InstantCommand(
                    () -> PoseEstimator.getInstance().resetPose(
                        new Pose2d(x.get(), y.get(), new Rotation2d(rotation.get())))).ignoringDisable(true)
                );
            }
        });
        TunablesManager.add("PoseEstimator", PoseEstimator.getInstance());
        new Trigger(DriverStation::isDisabled).whileTrue(swerveCommands.stop());//.alongWith(allCommands.stopAll()));
        SignalLogger.setPath("/media/sdb1/"); // Cofigure pheonixLib logging path
        configureDrive();
        // configureOperator();
        configureAuto();
    }

    private void configureDrive() {
        TunableCommand driveCommand = swerveCommands.driverController(
                driverController::getLeftY,
                driverController::getLeftX,
                driverController::getRightX,
                Degrees::zero,
                () -> false,
                driverController.leftBumper().negate()::getAsBoolean,
                driverController.rightBumper()::getAsBoolean);

        swerve.setDefaultCommand(driveCommand);
        TunablesManager.add("Swerve/drive command", driveCommand.fullTunable());

        driverController.leftTrigger().or(driverController.rightTrigger()).onTrue(swerveCommands.xWheelLock());

        TunablesManager.add("Swerve/modules control mode",
                swerveCommands.controlModules(
                        driverController::getLeftX,
                        driverController::getLeftY,
                        driverController::getRightY).fullTunable());

        driverController.start().onTrue(new InstantCommand(() -> {
            // Reset with intake facing driver and NOT shooter because Tomer wants:
            PoseEstimator.getInstance().resetYaw(Rotation2d.fromDegrees(RobotContainer.isRedAlliance() ? 180 : 0));
        }));
    }

    // public void configureOperator() {
    //     TunablesManager.add("Shot Control", shotControl);

    //     operatorController.leftTrigger().whileTrue(allCommands.intake());
    //     operatorController.y().whileTrue(allCommands.delivery(operatorController::getRightY, operatorController::getLeftY,
    //         operatorController.povRight().or(operatorController.povLeft()), operatorController.povLeft()));
    //     operatorController.a().whileTrue(allCommands.rehomeHood());
    //     hood.setDefaultCommand(allCommands.hoodFollow(() -> HoodConstants.MIN_ANGLE));
    //     index.setDefaultCommand(allCommands.manualIndex(operatorController::getRightY));
    //     roller.setDefaultCommand(allCommands.manualRoller(operatorController::getLeftY));
    //     flywheel.setDefaultCommand(allCommands.manualFlywheel(operatorController::getLeftY));

    //     Command shotCommand = CommandsUtils.dynamicSwitchBetweenCommands(
    //         shotControl::shoot,
    //         allCommands.shoot(shotControl::getRpm, shotControl::getHoodAngle, operatorController::getRightY, operatorController::getLeftY,
    //             operatorController.povRight().or(operatorController.povLeft()), operatorController.povLeft()),
    //         allCommands.getReadyToShoot(shotControl::getRpm, shotControl::getHoodAngle));
        
    //     operatorController.rightTrigger().whileTrue(shotCommand);
    //     operatorController.rightBumper().whileTrue(allCommands.shootSetpoint(operatorController::getRightY, operatorController::getLeftY,
    //             operatorController.povRight().or(operatorController.povLeft()), operatorController.povLeft()));

    //     operatorController.povLeft().whileTrue(allCommands.closeSlptake()).and(operatorController.rightTrigger().negate());
    //     operatorController.povRight().whileTrue(allCommands.openSlaptake()).and(operatorController.rightTrigger().negate());

    //     operatorController.povUp().onTrue(new InstantCommand(() -> shotControl.adjustRpmOffset(25)).ignoringDisable(true));
    //     operatorController.povDown().onTrue(new InstantCommand(() -> shotControl.adjustRpmOffset(-25)).ignoringDisable(true));
    //     operatorController.x().onTrue(new InstantCommand(() -> shotControl.adjustHoodOffset(-2.5)));
    //     operatorController.b().onTrue(new InstantCommand(() -> shotControl.adjustHoodOffset(2.5)));

    //     TunablesManager.add("Tunable Shoot Command", allCommands.tunableShoot().fullTunable());
    // }

    public void configureAuto() {
        Field2d field = new Field2d();

        PoseEstimator.registerCallbackOnPoseUpdate((pose) -> {
            field.setRobotPose(pose);
        });

        SmartDashboard.putData(field);

        @SuppressWarnings("resource")
        Alert autoNotMatching = new Alert("Auto config not matching GUI!", AlertType.kWarning);
        autoNotMatching.set(!PathPlanner.ROBOT_CONFIG.hasValidConfig()); // Check that configs match GUI

        AutoBuilder.configure(PoseEstimator.getInstance()::getEstimatedPose, PoseEstimator.getInstance()::resetPose,
                swerve::getRobotRelativeChassisSpeeds, (speeds, feedforwards) -> {
                    swerve.driveChassisSpeeds(speeds, false, true);
                }, PathPlanner.FOLLOWING_CONTROLLER, PathPlanner.ROBOT_CONFIG, RobotContainer::isRedAlliance, swerve);
        
        // NamedCommands.registerCommand("stopAll", allCommands.stopAll());
        // NamedCommands.registerCommand("intake", allCommands.intake());
        // Command autoShotCommand = CommandsUtils.dynamicSwitchBetweenCommands(
        //     shotControl::shoot,
        //     allCommands.shoot(shotControl::getRpm, shotControl::getHoodAngle,
        //         () -> 0, () -> 0, () -> false, () -> false),
        //     allCommands.getReadyToShoot(shotControl::getRpm, shotControl::getHoodAngle)).alongWith(swerveCommands.autoTurn(shotControl::getDriveAngle));
        // NamedCommands.registerCommand("shoot", allCommands.shoot(shotControl::getRpm, shotControl::getHoodAngle,
        //         () -> 0, () -> 0, () -> false, () -> false));

        autoChooser = AutoBuilder.buildAutoChooser();
        // autoChooser.addOption("Just Shoot Mid", allCommands.shoot(shotControl::getRpm, shotControl::getHoodAngle, () -> 0, () -> 0, () -> false, () -> false));
        SmartDashboard.putData("Auto Chooser", autoChooser);

        autoChooser.onChange((command) -> {
            if (!command.getName().equals("None")) {
                try {
                    List<PathPlannerPath> paths = PathPlannerAuto.getPathGroupFromAutoFile(command.getName());
                    List<Pose2d> poses = new ArrayList<>();

                    for (PathPlannerPath path : paths) {
                        for (Pose2d pose : path.getPathPoses()) {
                            poses.add(isRedAlliance() ? FlippingUtil.flipFieldPose(pose) : pose);
                        }
                    }
                    field.getObject("Auto Trajectory").setPoses(poses);
                } catch (Exception e) {
                    System.out.println("Auto Trajectory Loading Failed!");
                }
            } else {
                field.getObject("Auto Trajectory").setPose(PoseEstimator.getInstance().getEstimatedPose());
            }
        });
    }

    public void enterSubsystemsIntoTest() {
        swerve.coastAll();
    }

    public void periodicUpdate() {
        // shotControl.update(
        //     PoseEstimator.getInstance().getEstimatedPose(),
        //     isRedAlliance(),
        //     swerve.getFieldRelativeChassisSpeeds(),
        //     swerve.getRobotRelativeChassisSpeeds(),
        //     swerve.getRobotPitchDeg(),
        //     swerve.getRobotRollDeg()
        // );
    }

    public static boolean isRedAlliance() {
        if (DriverStation.getAlliance().isPresent()) {
          lastAlliance = DriverStation.getAlliance().get();
        }
        return lastAlliance == Alliance.Red;
    }

    public Command getAutonomousCommand() {
        // Command shotCommand = CommandsUtils.dynamicSwitchBetweenCommands(
        //     shotControl::shoot,
        //     allCommands.shoot(shotControl::getRpm, shotControl::getAngle),
        //     allCommands.getReadyToShoot(shotControl::getRpm, shotControl::getAngle));
        // return swerveCommands.autoDrive().andThen(shotCommand);
        return autoChooser.getSelected();
    }
}
 
