package frc.robot.shooting;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;

import com.pathplanner.lib.util.FlippingUtil;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.Angle;
import frc.robot.shooting.ProjectileSimulator.SimParameters;
import frc.robot.subsystems.flywheel.FlywheelConstants;
import frc.robot.subsystems.hood.HoodConstants;

public final class ShotConstants {
    public final static SimParameters PARAMETERS = new SimParameters(
        0.215,
        0.1501,
        0.47,
        0.2, // This
        1.225,
        0.51,
        0.1016,
        1.83,
        0.4765, // This
        45.0,
        0.005,
        1500,
        FlywheelConstants.MAX_VELOCITY.in(RPM),
        25,
        5.0
    );

    public static final ShotCalculator.Config CONFIG = new ShotCalculator.Config();
    static {
        CONFIG.launcherOffsetX = 0.183;
        CONFIG.launcherOffsetY = 0.0;
    }

    public static final Angle MIN_ANGLE = Degrees.of(90).minus(HoodConstants.MAX_ANGLE);
    public static final Angle MAX_ANGLE = Degrees.of(90).minus(HoodConstants.MIN_ANGLE);
    public static final Angle ANGLE_STEP = Degrees.one();

    public static final double POSE_CONFIDENCE = 0.9;
    
    public static final Translation2d BLUE_HUB = new Translation2d(4.6, 4.035);
    public static final Translation2d RED_HUB = FlippingUtil.flipFieldPosition(BLUE_HUB);
    public static final Translation2d RED_HUB_HEADING = new Translation2d(-1, 0);
    public static final Translation2d BLUE_HUB_HEADING = new Translation2d(1, 0);

    public static final double SHOT_CONFIDENCE_FILTER_THRESHOLD = 60;

    public static final ShotLUT SHOT_MEASUREMENTS = new ShotLUT();

    static {
        SHOT_MEASUREMENTS.put(0.0, 0.0, 0.0, 0.0);
    }
}
