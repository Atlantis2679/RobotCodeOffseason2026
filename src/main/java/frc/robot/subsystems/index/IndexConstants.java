package frc.robot.subsystems.index;

import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Time;

public final class IndexConstants {
    public static final Voltage MAX_VOLTAGE = Units.Volts.of(12);
    public static final Current STATOR_CURRENT_LIMIT = Units.Amps.of(90);
    public static final Current SUPPLY_CURRENT_LIMIT = Units.Amps.of(60);
    public static final Current SUPPLY_CURRENT_LOWER_LIMIT = Units.Amps.of(40);
    public static final Time SUPPLY_CURRENT_LOWER_TIME = Units.Seconds.of(2);
}
