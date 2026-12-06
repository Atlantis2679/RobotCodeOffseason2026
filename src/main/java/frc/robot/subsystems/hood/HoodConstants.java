package frc.robot.subsystems.hood;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.Constants.ROBOT_PERIOD;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public final class HoodConstants {
    public static final Current CURRENT_LIMIT = Amps.of(20);
    public static final Voltage MAX_VOLTAGE = Volts.of(12);

    public static final Current HOMING_CURRENT_LIMIT = Amps.of(1);
    public static final Voltage HOMING_VOLTAGE = Volts.of(-3);

    public static final double GEAR_RATIO = 12.5 * 25;

    public static final double kP = 200;
    public static final double kI = 0.0;
    public static final double kD = 1;

    public static final Angle MAX_ANGLE = Degrees.of(50.5);
    public static final Angle MIN_ANGLE = Degrees.of(10.5);

    public static final Angle REACH_ANGLE_THRESHOLD = Degrees.of(0.5);

    public static final Angle ENCODER_OFFSET = Degrees.of(5.3);

    public static final AngularVelocity VELOCITY_STUCK_THRESHOLD = RPM.one();

    public static final Time STUCK_DEBOUNCE_TIME = ROBOT_PERIOD.times(5);
}
