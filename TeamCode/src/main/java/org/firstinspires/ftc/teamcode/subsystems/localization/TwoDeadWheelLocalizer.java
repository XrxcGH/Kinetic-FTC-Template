// SPDX-License-Identifier: Apache-2.0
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
    private final ImuHeading heading = new ImuHeading();
    private double lastPar, lastPerp, lastHeading, lastMs, omega;
    /** How far each pod rolled (inches) and the robot turned (radians) in the last read. */
    private double rolledPar, rolledPerp, turned;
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
        double h = imu.headingRad();
        requireTurn(heading.turnedTo(h), nowMs);
        headingAnyway = heading.read(h, pose[2]); // from here on the heading is good, whatever the pods say
        double a = par.position();
        double b = perp.position();
        double tpi = ThreeDeadWheelLocalizer.ticksPerInch(resolved);
        double parY = RobotConstants.Localizer.PAR_LEFT_Y_IN;
        double perpX = RobotConstants.Localizer.PERP_X_IN;
        rolledPar = started ? DeadWheelMath.inches(a - lastPar, tpi) : 0;
        rolledPerp = started ? DeadWheelMath.inches(b - lastPerp, tpi) : 0;
        turned = DeadWheelMath.wrap(h - (started ? lastHeading : h));
        // a failed read changes nothing, so the next good one measures the whole way since the last good one
        if (started) {
            requireRoll(rolledPar, nowMs);
            requireRoll(rolledPerp, nowMs);
            double dTheta = turned;
            DeadWheelMath.twoWheelTwist(rolledPar, rolledPerp, dTheta, parY, perpX, twist);
            if (ThreeDeadWheelLocalizer.finite(twist)) DeadWheelMath.integrate(pose, twist[0], twist[1], twist[2]);
            double dt = (nowMs - lastMs) / 1000.0;
            if (dt > 0) omega = dTheta / dt;
        } else {
            pose[2] = headingAnyway;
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
        heading.set(headingRad); // the pose lives here
    }

    /** The next read only sets the reference: nobody measured how far the encoders counted meanwhile. */
    @Override
    protected void startAgain() {
        started = false;
        heading.forget();
    }

    /** Built once; the names are for the Driver Station. */
    @Override
    protected PodWatch pods() {
        return new PodWatch(new String[]{ThreeDeadWheelLocalizer.podName("parallel", RobotConstants.Hardware.PAR_LEFT),
                        ThreeDeadWheelLocalizer.podName("perpendicular", RobotConstants.Hardware.PERP), "the hub IMU"},
                new String[]{"Localizer.PAR_LEFT_DIRECTION", "Localizer.PERP_DIRECTION",
                        "Localizer.IMU_LOGO_FACING, Localizer.IMU_USB_FACING,"},
                new boolean[]{false, false, true});
    }

    @Override
    protected void reportPods(PodWatch w, double[] poseBefore) {
        w.pod(0, PodWatch.whileTurning(w.forward(), -RobotConstants.Localizer.PAR_LEFT_Y_IN * w.turn()), rolledPar);
        w.pod(1, PodWatch.whileTurning(w.left(), RobotConstants.Localizer.PERP_X_IN * w.turn()), rolledPerp);
        w.pod(2, w.turn() * PodWatch.GYRO_RADIUS_IN, turned * PodWatch.GYRO_RADIUS_IN);
    }

    /** The drive encoders are not asked: dead wheels often use the drive motors' encoder ports. */
    @Override
    public void driveMotion(double[] powers, double[] wheels) {
        super.driveMotion(powers, null);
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
