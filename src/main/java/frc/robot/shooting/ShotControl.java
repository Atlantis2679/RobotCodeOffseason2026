package frc.robot.shooting;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static frc.robot.shooting.ShotConstants.*;
import static frc.robot.subsystems.hood.HoodConstants.MAX_ANGLE;
import static frc.robot.subsystems.hood.HoodConstants.MIN_ANGLE;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.shooting.ShotCalculator.LaunchParameters;
import frc.robot.shooting.ShotCalculator.ShotInputs;
import team2679.atlantiskit.logfields.LogFieldsTable;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;
import team2679.atlantiskit.valueholders.DoubleHolder;

public class ShotControl implements Tunable {
    private final ProjectileSimulator sim;
    
    private final ShotLUT lut;

    private final ShotCalculator shotCalculator;

    private DoubleHolder shotConfidenceFilter = new DoubleHolder(SHOT_CONFIDENCE_FILTER_THRESHOLD);

    private LaunchParameters shotParams = LaunchParameters.INVALID;

    private final LogFieldsTable fieldsTable = new LogFieldsTable("Shot Control");

    private boolean shoot = false;

    private double rpmAdjusment = 0;
    private double hoodAdjusment = 0;

    public ShotControl() {
        sim = new ProjectileSimulator(PARAMETERS);
        lut = sim.generateVariableAngleShotLUT(90 - MAX_ANGLE.in(Degrees), 90 - MIN_ANGLE.in(Degrees), ANGLE_STEP.in(Degrees));
        shotCalculator = new ShotCalculator(CONFIG);
        shotCalculator.loadShotLUT(lut);
    }

    public void update(Pose2d robotPose, boolean isRedAlliance, ChassisSpeeds fieldSpeeds, ChassisSpeeds robotSpeeds, double robotPitchDeg, double robotRollDeg) {
        Translation2d target = isRedAlliance ? RED_HUB : BLUE_HUB;
        Translation2d targetHeading = isRedAlliance ? RED_HUB_HEADING : BLUE_HUB_HEADING;
        ShotInputs inputs = new ShotInputs(robotPose, fieldSpeeds, robotSpeeds, target,
            targetHeading, POSE_CONFIDENCE);
        fieldsTable.recordOutput("Inputs", inputs);
        LaunchParameters nextShot = shotCalculator.calculate(inputs);
        if (nextShot.isValid()) {
            this.shotParams = nextShot;
            shoot = nextShot.confidence() > shotConfidenceFilter.get();
        }
        fieldsTable.recordOutput("Shot Params", shotParams);
        fieldsTable.recordOutput("Shoot", shoot);
        SmartDashboard.putNumber("Shot RPM adjustment", rpmAdjusment);
        SmartDashboard.putNumber("Shot Hood angle adjustment", hoodAdjusment);
    }

    public void adjustRpmOffset(double rpm) {
        rpmAdjusment += rpm;
        shotCalculator.adjustOffset(rpm);
    }

    public void adjustHoodOffset(double angle) {
        hoodAdjusment += angle;
    }

    public AngularVelocity getRpm() {
        return RPM.of(shotParams.rpm());
    }

    public Angle getHoodAngle() {
        return Degrees.of(90 - shotCalculator.getHoodAngle(shotParams.solvedDistanceM()) + hoodAdjusment);
    }

    public double getDriveRotationRPS() {
        return shotParams.driveAngularVelocityRadPerSec() / (2 * Math.PI);
    }

    public Angle getDriveAngle() {
        return shotParams.driveAngle().getMeasure();
    }

    public boolean shoot() {
        return shoot;
    }

    @Override
    public void initTunable(TunableBuilder builder) {
        builder.addDoubleProperty("Shot Confidence Filter", shotConfidenceFilter::get, shotConfidenceFilter::set);
    }
}
