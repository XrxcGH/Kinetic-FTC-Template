package org.firstinspires.ftc.teamcode.subsystems.localization;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.hardware.Resolved;

/**
 * Two dead wheels and the hub IMU: one parallel pod and one perpendicular pod, read through motor encoder ports, with
 * the heading from the IMU.
 *
 * <p>Setup from {@code RobotConstants.Localizer}: the resolved {@code DEAD_WHEEL_TICKS_PER_IN} (the pod's from
 * {@code Setup.ODOMETRY_POD} while it is 0, read each loop so a tuned value applies at once), the pod positions from
 * the tracking center ({@code PAR_LEFT_Y_IN}, left positive, is the parallel pod; {@code PERP_X_IN}, forward positive,
 * the perpendicular pod), the two pod directions, and the hub's mounting ({@code IMU_LOGO_FACING} and
 * {@code IMU_USB_FACING}). The kinematics are in {@link DeadWheelMath}; the turn rate is the IMU heading's change over
 * the loop time, so the IMU is read once per {@link #update()}.
 */
public class TwoDeadWheelLocalizer extends Localizers.Base {
    private final Localizers.Encoder par, perp;
    private final Localizers.HeadingSensor imu;
    private final Resolved resolved;
    private final double[] twist = new double[3];
    private double lastPar, lastPerp, lastHeading, lastMs, omega;
    private boolean started;

    /** The pods named in {@code RobotConstants.Hardware} (PAR_LEFT and PERP) and the hub IMU. */
    public TwoDeadWheelLocalizer(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    /** As above, with these resolved pod ticks (null: {@link Resolved#fromConstants()}). */
    public TwoDeadWheelLocalizer(HardwareMap hardwareMap, Resolved resolved) {
        this(Localizers.motorEncoder(hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.PAR_LEFT),
                        RobotConstants.Localizer.PAR_LEFT_DIRECTION),
                Localizers.motorEncoder(hardwareMap.get(DcMotorEx.class, RobotConstants.Hardware.PERP),
                        RobotConstants.Localizer.PERP_DIRECTION),
                Localizers.hubImu(hardwareMap), new VisionCorrection(), resolved);
    }

    /**
     * Two encoders (positive rolling forward and left) and a heading sensor, with the pod ticks {@code RobotConstants}
     * resolves to ({@link Resolved#fromConstants()}).
     */
    public TwoDeadWheelLocalizer(Localizers.Encoder par, Localizers.Encoder perp, Localizers.HeadingSensor imu,
            VisionCorrection correction) {
        this(par, perp, imu, correction, null);
    }

    /** As above, with these resolved pod ticks (null: {@link Resolved#fromConstants()}). */
    public TwoDeadWheelLocalizer(Localizers.Encoder par, Localizers.Encoder perp, Localizers.HeadingSensor imu,
            VisionCorrection correction, Resolved resolved) {
        super(correction);
        this.resolved = resolved == null ? Resolved.fromConstants() : resolved;
        this.par = par;
        this.perp = perp;
        this.imu = imu;
    }

    @Override
    protected void read(double nowMs) {
        double a = par.position();
        double b = perp.position();
        double h = imu.headingRad();
        double tpi = ThreeDeadWheelLocalizer.ticksPerInch(resolved);
        double parY = RobotConstants.Localizer.PAR_LEFT_Y_IN;
        double perpX = RobotConstants.Localizer.PERP_X_IN;
        if (Double.isNaN(h)) {
            if (!started) return; // no reference heading yet: start on the next good reading
            h = lastHeading; // an IMU glitch: no turn this loop
        }
        if (started) {
            double dTheta = DeadWheelMath.wrap(h - lastHeading);
            DeadWheelMath.twoWheelTwist(DeadWheelMath.inches(a - lastPar, tpi), DeadWheelMath.inches(b - lastPerp, tpi),
                    dTheta, parY, perpX, twist);
            if (ThreeDeadWheelLocalizer.finite(twist)) DeadWheelMath.integrate(pose, twist[0], twist[1], twist[2]);
            double dt = (nowMs - lastMs) / 1000.0;
            if (dt > 0) omega = dTheta / dt;
        }
        lastPar = a;
        lastPerp = b;
        lastHeading = h;
        lastMs = nowMs;
        started = true;
        DeadWheelMath.twoWheelTwist(DeadWheelMath.inches(par.velocity(), tpi),
                DeadWheelMath.inches(perp.velocity(), tpi), omega, parY, perpX, twist);
        if (ThreeDeadWheelLocalizer.finite(twist)) {
            DeadWheelMath.toField(twist[0], twist[1], twist[2], pose[2], velocity);
        }
    }

    @Override
    protected void writePose(double x, double y, double headingRad) {
        // the pose lives here; later IMU readings count from the new heading
    }

    @Override
    protected String deviceStatus() {
        return "2 dead wheels and the IMU";
    }

    @Override
    public String type() {
        return Localizers.DEAD_WHEELS_2;
    }
}
