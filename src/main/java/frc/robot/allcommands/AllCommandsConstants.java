package frc.robot.allcommands;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.RPM;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.units.measure.Voltage;

public final class AllCommandsConstants {
    public static final Voltage ROLLER_VOLTAGE = Volts.of(8);
    public static final Voltage INDEX_VOLTAGE = Volts.of(12);
    public static final Voltage INDEX_BACKWARDS_VOLTAGE = Volts.of(-12);
    public static final Time SLAPTAKE_OPEN_TIME_SHOOT = Seconds.one();
    public static final Time SLAPTAKE_CLOSE_TIME_SHOOT = Seconds.one();
    public static final Angle SETPOINT_ANGLE = Degrees.of(23);
    public static final AngularVelocity SETPOINT_VELOCITY = RPM.of(2700);
}
