package frc.robot;

import static edu.wpi.first.units.Units.Seconds;

import org.littletonrobotics.junction.LoggedRobot;

import edu.wpi.first.units.measure.Time;

public final class Constants {
    public static final boolean REPLAY = false;

    public static final Time ROBOT_PERIOD = Seconds.of(LoggedRobot.defaultPeriodSecs);
}
