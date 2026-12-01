package frc.robot.subsystems.slaptake;

import static frc.robot.Constants.ROBOT_PERIOD;

import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public final class SlaptakeConstants {
    public static final Current CURRENT_LIMIT = Units.Amps.of(40);
    public static final Voltage MAX_VOLTAGE = Units.Volts.of(12);
    
    public static final Voltage OPEN_VOLTAGE = Units.Volts.of(2);
    public static final Voltage CLOSE_VOLTAGE = Units.Volts.of(-2);

    public static final Angle ENCODER_OFFSET = Units.Degrees.of(64.9);

    public static final double KS = 0;
    public static final double KV = 0;
    public static final double KG = 0;

    public static final double KP = 0;
    public static final double KI = 0;
    public static final double KD = 0;

    public static final AngularVelocity MAX_VELOCITY = Units.RPM.of(0);
    public static final AngularAcceleration MAX_ACCELERATION = Units.DegreesPerSecondPerSecond.of(0); 

    public static final Angle ANGLE_TOLERANCE = Units.Degrees.of(4);

    public static final Angle CLOSE_ANGLE = Units.Degrees.of(245);
    public static final Angle OPEN_ANGLE = Units.Degrees.of(90);

    public static final Time ENCODER_CONNECTED_DEBOUNCE_TIME = ROBOT_PERIOD.times(5);
}
