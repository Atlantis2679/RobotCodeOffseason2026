package frc.robot.utils;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.AngleUnit;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.utils.MathUtils.Bounds;
import team2679.atlantiskit.tunables.Tunable;
import team2679.atlantiskit.tunables.TunableBuilder;

public class RotationalSensorHelper implements Tunable {
    private Angle measuredAngle;
    private Angle offset;
    private Angle previousAngle;
    private Time currTime;
    private Time prevTime;
    private Angle calculatedAngle;

    private boolean continousWrapEnabled;
    private Bounds<AngleUnit, Angle> wrapBounds;

    public RotationalSensorHelper(Angle initialMeasuredAngle, Angle initialOffset) {
        measuredAngle = initialMeasuredAngle;
        offset = initialOffset;
        prevTime = Seconds.of(Timer.getTimestamp());
        currTime = prevTime;
        recalculateAngle();
        previousAngle = calculatedAngle;
    }

    public RotationalSensorHelper(Angle initalMeasuredAngle) {
        this(initalMeasuredAngle, Degrees.zero());
    }

    public void update(Angle measuredAngle) {
        this.measuredAngle = measuredAngle;
        prevTime = currTime;
        currTime = Seconds.of(Timer.getTimestamp());
        previousAngle = calculatedAngle;
        recalculateAngle();
    }

    public void recalculateAngle() {
        calculatedAngle = measuredAngle.minus(offset);
        if (continousWrapEnabled) {
            calculatedAngle = wrapBounds.wrap(calculatedAngle);
        }
    }

    public void resetAngle(Angle newAngle) {
        setOffset(measuredAngle.minus(newAngle));
    }

    public void enableContinuousWrap(Bounds<AngleUnit, Angle> wrapBounds) {
        continousWrapEnabled = true;
        this.wrapBounds = wrapBounds;
        recalculateAngle();
    }

    public void setOffset(Angle offset) {
        previousAngle = previousAngle.plus(this.offset).minus(offset);
        if(continousWrapEnabled)
            previousAngle = wrapBounds.wrap(previousAngle);
        this.offset = offset;
        recalculateAngle();
    }

    public Angle getAngle() {
        return calculatedAngle;
    }

    public Angle getMeasuredAngle() {
        return measuredAngle;
    }

    public AngularVelocity getVelocity() {
        Time dt = currTime.minus(prevTime);
        return getAngle().minus(previousAngle).div(dt);
    }

    public Angle getOffset() {
        return offset;
    }

    @Override
    public void initTunable(TunableBuilder builder) {
        builder.addChild("Wrap Bounds", wrapBounds);
        builder.addDoubleProperty("Offset (Degrees)", () -> this.getOffset().in(Degrees), (value) -> this.setOffset(Degrees.of(value)));
        builder.addDoubleProperty("Angle (Degrees)",  () -> this.getAngle().in(Degrees), (value) -> this.resetAngle(Degrees.of(value)));
    }
}