package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Minute;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.ROBOT_PERIOD;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public final class HoodConstants {
    public static final Current CURRENT_LIMIT = Amps.of(40);
    public static final Voltage MAX_VOLTAGE = Volts.of(12);

    public static final Current HOMING_CURRENT_LIMIT = Amps.of(10);
    public static final Voltage HOMING_VOLTAGE = Volts.of(5);

    public static final double GEAR_RATIO = 25;

    public static final double kS = 0.0;
    public static final double kV = 0.0;

    public static final double kP = 0.0;
    public static final double kI = 0.0;
    public static final double kD = 0.0;

    public static final Angle MAX_ANGLE = Degrees.of(0);
    public static final Angle MIN_ANGLE = Degrees.of(0);

    public static final Angle REACH_ANGLE_THRESHOLD = Degrees.of(0.5); 

    public static final AngularVelocity VELOCITY_STUCK_THRESHOLD = Degrees.per(Minute).one();

    public static final Time STUCK_DEBOUNCE_TIME = ROBOT_PERIOD.times(5);
}
