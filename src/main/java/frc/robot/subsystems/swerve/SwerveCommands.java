package frc.robot.subsystems.swerve;

import static frc.robot.subsystems.swerve.SwerveConstants.Modules.MAX_SPEED_MPS;
import static edu.wpi.first.units.Units.Rotations;
import static frc.robot.subsystems.swerve.SwerveConstants.DriverController.*;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.robot.subsystems.poseestimation.PoseEstimator;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.tunables.TunablesManager;
import team2679.atlantiskit.tunables.extensions.TunableCommand;
import team2679.atlantiskit.valueholders.BooleanHolder;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class SwerveCommands {
  private final Swerve swerve;

  public SwerveCommands(Swerve swerve) {
    this.swerve = swerve;
    TunablesManager.add(swerve.getName() + "/tunableDriveForward", tunableDriveForward().fullTunable());
  }

  public TunableCommand driverController(DoubleSupplier forwardSupplier, DoubleSupplier sidewaysSupplier,
      DoubleSupplier rotationSupplier, Supplier<Angle> autoTurnAngle, BooleanSupplier autoTurn, BooleanSupplier isFieldRelativeSupplier, BooleanSupplier isSensetiveMode) {

    return new SwerveDriverController(swerve, forwardSupplier, sidewaysSupplier, rotationSupplier,
        autoTurnAngle, autoTurn, isFieldRelativeSupplier, isSensetiveMode);
  }

  public TunableCommand tunableDriveForward() {
    return TunableCommand.wrap((tunablesTable) -> {
      DoubleHolder forwardPrecentage = new DoubleHolder(0);
      tunablesTable.addNumber("forwardPrecentage", forwardPrecentage::get, forwardPrecentage::set);
      return driveForward(forwardPrecentage::get);
    });
  }

  public Command driveForward(DoubleSupplier forwardPrecentageSupplier) {
    return swerve.run(
      () -> swerve.drive(forwardPrecentageSupplier.getAsDouble() * MAX_SPEED_MPS, 0.0, 0.0, false, true));
  }

  public Command autoTurn(Supplier<Angle> target) {
    Bounds<AngleUnit, Angle> autoTurnAngleBounds = new Bounds<>(Rotations.of(-0.5), Rotations.of(0.5));
    @SuppressWarnings("resource")
    PIDController autoTurnPIDController = new PIDController(AUTO_TURN_KP, AUTO_TURN_KI, AUTO_TURN_KD);
    return swerve.run(
        () -> swerve.drive(0, 0,
        autoTurnPIDController.calculate(
          autoTurnAngleBounds.wrap(PoseEstimator.getInstance().getEstimatedPose().getRotation().getMeasure()).in(Rotations),
          autoTurnAngleBounds.wrap(target.get()).in(Rotations)
        ), true, false)).withName("Auto Turn");
  }

  public Command autoDrive() {
    return swerve.run(
      () -> swerve.drive(-0.5, 0, 0, false, false)
    ).withTimeout(3).finallyDo(swerve::stop).withName("autoDrive");
  }

  public Command xWheelLock() {
    return swerve.runOnce(() -> {
      SwerveModuleState[] moduleStates = new SwerveModuleState[4];
      moduleStates[0] = new SwerveModuleState(0, Rotation2d.fromDegrees(45));
      moduleStates[1] = new SwerveModuleState(0, Rotation2d.fromDegrees(-45));
      moduleStates[2] = new SwerveModuleState(0, Rotation2d.fromDegrees(135));
      moduleStates[3] = new SwerveModuleState(0, Rotation2d.fromDegrees(-135));

      swerve.setModulesState(moduleStates, true, false, false);
    }).withName("wheel lock");
  }

  public TunableCommand controlModules(DoubleSupplier turnXSupplier, DoubleSupplier turnYSupplier,
      DoubleSupplier speedSupplier) {
    return TunableCommand.wrap(tuneableBuilder -> {
      BooleanHolder optimizeState = tuneableBuilder.addBoolean("Optimize State", true);
      return new RunCommand(() -> {
        double turnY = turnYSupplier.getAsDouble();
        double turnX = turnXSupplier.getAsDouble();
        double speed = speedSupplier.getAsDouble();

        SwerveModuleState[] moduleStates = new SwerveModuleState[4];
        for (int i = 0; i < moduleStates.length; i++) {

          double turnAngleRadians = turnX != 0 || turnY != 0
              ? Math.atan2(turnY, turnX) - Math.toRadians(90)
              : 0;

          moduleStates[i] = new SwerveModuleState(
              speed * MAX_SPEED_MPS,
              new Rotation2d(turnAngleRadians));
        }
        swerve.setModulesState(moduleStates, optimizeState.get(), false, false);
      }, swerve);
    });
  }

  public Command stop() {
    return swerve.run(swerve::stop).ignoringDisable(true).withName("stop");
  }
}
