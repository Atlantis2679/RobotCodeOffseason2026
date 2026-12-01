package frc.robot.utils;

import java.util.Arrays;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.Measure;
import edu.wpi.first.units.Unit;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;
import team2679.atlantiskit.valueholders.ValueHolder;

public class MathUtils {
    public static class CosineWaveFollower implements Tunable {
        public double min, max, speed, timestamp;

        public CosineWaveFollower(double min, double max, double speed) {
            this.min = min;
            this.max = max;
            this.speed = speed;
            this.timestamp = 0;
        }

        public CosineWaveFollower(double min, double max) {
            this(min, max, Math.PI / 180);
        }

        public double getNext() {
            timestamp += speed;
            return cosineWave(timestamp, min, max);
        }

        public static double cosineWave(double timestamp, double min, double max) {
            double average = (max + min) / 2;
            double delta = (max - min) / 2;
            return average + delta * Math.cos(timestamp);
        }

        @Override
        public void initTunable(TunableBuilder builder) {
            builder.addDoubleProperty("min",  () -> this.min, (min) -> this.min = min);
            builder.addDoubleProperty("max",  () -> this.max, (max) -> this.max = max);
            builder.addDoubleProperty("speed", () -> this.speed, (speed) -> this.speed = speed);
        }
    }

    public static final class Bounds<U extends Unit, M extends Measure<U>> implements Tunable {
        private final U unit;
        private final ValueHolder<M> lowerBound;
        private final ValueHolder<M> upperBound;

        public Bounds(M lower, M upper) {
            unit = lower.unit();
            lowerBound = new ValueHolder<M>(lower);
            upperBound = new ValueHolder<M>(upper);
        }

        public M clamp(M value) {
            M lowerBound = this.lowerBound.get();
            M upperBound = this.upperBound.get();
            if (value.baseUnitMagnitude() < lowerBound.baseUnitMagnitude()) return lowerBound;
            if (value.baseUnitMagnitude() > upperBound.baseUnitMagnitude()) return upperBound;
            return value;
        }

        public boolean contains(M value) {
            return value.baseUnitMagnitude() >= lowerBound.get().baseUnitMagnitude() && value.baseUnitMagnitude() <= upperBound.get().baseUnitMagnitude();
        }

        @SuppressWarnings("unchecked")
        public M wrap(M value) {
            double wrapped = MathUtil.inputModulus(
                value.baseUnitMagnitude(),
                lowerBound.get().baseUnitMagnitude(),
                upperBound.get().baseUnitMagnitude());
            return (M) value.unit().ofBaseUnits(wrapped);
        }

        public M lowerBound() {
            return lowerBound.get();
        }

        public M upperBound() {
            return upperBound.get();
        }

        @SuppressWarnings("unchecked")
        @Override
        public void initTunable(TunableBuilder builder) {
            builder.addDoubleProperty("lowerBound", () -> lowerBound.get().in(unit), (value) -> lowerBound.set((M) unit.of(value)));
            builder.addDoubleProperty("upperBound", () -> upperBound.get().in(unit), (value) -> upperBound.set((M) unit.of(value)));
        }
    }

    public static double avg(double... values) {
        double sum = 0.0;
        for (double v : values) {
            sum += v;
        }
        return sum / values.length;
    }

    public static double median(double... arr) {
        int n = arr.length;
        Arrays.sort(arr);
        if (n % 2 != 0) {
          return arr[n / 2];
        }
        return avg(arr[n / 2], arr[n / 2 + 1]);
    }

    public static boolean inRange(double value, double lowerBound, double upperBound) {
        return value >= lowerBound && value <= upperBound;
    }
}
