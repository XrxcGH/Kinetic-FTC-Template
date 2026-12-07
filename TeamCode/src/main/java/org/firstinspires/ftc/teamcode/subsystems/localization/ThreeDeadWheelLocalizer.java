package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Three dead wheels: two parallel pods (left and right) and one perpendicular pod, read through motor encoder ports.
 * The heading comes from the parallel pods' difference, so no IMU is needed.
 *
 * <p>Setup from {@code RobotConstants.Localizer}: {@code DEAD_WHEEL_TICKS_PER_IN}, the pod positions from the tracking
 * center ({@code PAR_LEFT_Y_IN} and {@code PAR_RIGHT_Y_IN} left positive, {@code PERP_X_IN} forward positive), and the
 * three pod directions. The kinematics are in {@link DeadWheelMath}. Six encoder reads per {@link #update()} (position
 * and velocity of each pod; free with the hubs' bulk caching on).
 */
public class ThreeDeadWheelLocalizer extends Localizers.Base {
    private final Localizers.Encoder parLeft, parRight, perp;
    private final double[] twist = new double[3];
    private double lastLeft, lastRight, lastPerp;
    private boolean started;

    /** The pods named in {@code RobotConstants.Hardware} (PAR_LEFT, PAR_RIGHT, PERP), set up from RobotConstants. */
    public ThreeDeadWheelLocalizer(HardwareMap hardwareMap) {
        this(Localizers.motorEncoder(hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.PAR_LEFT),
                        RobotConstants.Localizer.PAR_LEFT_DIRECTION),
                Localizers.motorEncoder(hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.PAR_RIGHT),
                        RobotConstants.Localizer.PAR_RIGHT_DIRECTION),
                Localizers.motorEncoder(hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.PERP),
                        RobotConstants.Localizer.PERP_DIRECTION),
                new VisionCorrection());
    }

    /** Three encoders, each counted positive rolling forward (parallel) or left (perpendicular). */
    public ThreeDeadWheelLocalizer(Localizers.Encoder parLeft, Localizers.Encoder parRight, Localizers.Encoder perp,
            VisionCorrection correction) {
        super(correction);
        this.parLeft = parLeft;
        this.parRight = parRight;
        this.perp = perp;
    }

    @Override
    protected void read(double nowMs) {
        double l = parLeft.position();
        double r = parRight.position();
        double p = perp.position();
        double tpi = ticksPerInch();
        double leftY = RobotConstants.Localizer.PAR_LEFT_Y_IN;
        double rightY = RobotConstants.Localizer.PAR_RIGHT_Y_IN;
        double perpX = RobotConstants.Localizer.PERP_X_IN;
        if (started) {
            DeadWheelMath.threeWheelTwist(DeadWheelMath.inches(l - lastLeft, tpi),
                    DeadWheelMath.inches(r - lastRight, tpi), DeadWheelMath.inches(p - lastPerp, tpi), leftY, rightY,
                    perpX, twist);
            if (finite(twist)) DeadWheelMath.integrate(pose, twist[0], twist[1], twist[2]);
        }
        lastLeft = l;
        lastRight = r;
        lastPerp = p;
        started = true;
        DeadWheelMath.threeWheelTwist(DeadWheelMath.inches(parLeft.velocity(), tpi),
                DeadWheelMath.inches(parRight.velocity(), tpi), DeadWheelMath.inches(perp.velocity(), tpi), leftY,
                rightY, perpX, twist);
        if (finite(twist)) DeadWheelMath.toField(twist[0], twist[1], twist[2], pose[2], velocity);
    }

    @Override
    protected void writePose(double x, double y, double headingRad) {
        // the pose lives here; the encoders keep counting from where they are
    }

    @Override
    protected String deviceStatus() {
        return "3 dead wheels";
    }

    @Override
    public String type() {
        return Localizers.DEAD_WHEELS_3;
    }

    /**
     * {@code RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN}; throws when it is not above 0, so the error shows in
     * {@link #status()} instead of the pose freezing silently.
     */
    static double ticksPerInch() {
        double tpi = RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN;
        if (!(tpi > 0)) {
            throw new IllegalStateException("RobotConstants.Localizer.DEAD_WHEEL_TICKS_PER_IN is " + tpi
                    + "; it must be above 0.");
        }
        return tpi;
    }

    static boolean finite(double[] v) {
        for (double d : v) {
            if (Double.isNaN(d) || Double.isInfinite(d)) return false;
        }
        return true;
    }
}
