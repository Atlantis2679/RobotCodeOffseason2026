package frc.robot.subsystems.flywheel;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public final class FlywheelConstants {
    public static final Current STATOR_CURRENT_LIMIT = Units.Amps.of(80);
    public static final Current SUPPLY_CURRENT_LIMIT = Units.Amps.of(40);
    public static final Current SUPPLY_CURRENT_LOWER_LIMIT = Units.Amps.of(20);
    public static final Time SUPPLY_CURRENT_LOWER_TIME = Units.Seconds.of(2);

    public static final Voltage MAX_VOLTAGE = Units.Volts.of(12);
    public static final AngularVelocity MAX_VELOCITY = Units.RPM.of(3200);

    public static final AngularVelocity VELOCITY_TOLERANCE = Units.RPM.of(70);

    public static final double GEAR_RATIO =  72.0 / 48;

    public static final double kS = 0.26702;
    public static final double kV = 0.17563;
    public static final double kA = 0.0088221;
    public static final double kP = 0.25805;
}
