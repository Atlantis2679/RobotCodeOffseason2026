package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

public final class HoodConstants {
    public static final Current CURRENT_LIMIT = Amps.of(40);
    public static final Voltage MAX_VOLTAGE = Volts.of(12);

    public static final double GEAR_RATIO = 0.0;

    public static final double kS = 0.0;
    public static final double kV = 0.0;

    public static final double kP = 0.0;
    public static final double kI = 0.0;
    public static final double kD = 0.0;

    public static final Angle ANGLE_TOLERANCE = Degrees.of(0);

    public static final Angle MAX_ANGLE = Degrees.of(0);
    public static final Angle MIN_ANGLE = Degrees.of(0);

    public static final Angle ENCODER_OFFSET = Degrees.of(0.0);
}
