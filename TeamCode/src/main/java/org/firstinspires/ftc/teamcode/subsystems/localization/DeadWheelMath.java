// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.localization;

/**
 * Dead-wheel kinematics, with no hardware, so the unit tests check them by hand. Both dead-wheel localizers call it.
 *
 * <p>Robot frame: x forward, y left, heading counterclockwise. A parallel pod at lateral position y (left positive)
 * rolls {@code dx - y * dTheta} when the robot moves (dx, dy, dTheta); a perpendicular pod at forward position x
 * (forward positive) rolls {@code dy + x * dTheta}. In a counterclockwise turn the left pod rolls backward and the
 * right pod forward. The same formulas turn pod speeds into robot speeds, because they are linear.
 *
 * <p>Every method writes into an array the caller owns, so a loop allocates nothing.
 */
public final class DeadWheelMath {
    /** Below this turn (radians) the arc formulas use their series, which avoids dividing by zero. */
    private static final double SMALL_TURN = 1e-6;

    private DeadWheelMath() {
    }

    /**
     * Three dead wheels: the robot's motion from each pod's travel (inches, each counted positive in its own forward
     * or left direction). Writes {dx, dy, dTheta} in the robot frame into {@code out}.
     *
     * @param parLeftY  lateral position of the left parallel pod (inches, left positive)
     * @param parRightY lateral position of the right parallel pod (inches, left positive, so usually negative)
     * @param perpX     forward position of the perpendicular pod (inches, forward positive)
     * @throws IllegalArgumentException when the two parallel pods are at the same lateral position
     */
    public static void threeWheelTwist(double dParLeft, double dParRight, double dPerp, double parLeftY,
            double parRightY, double perpX, double[] out) {
        double separation = parLeftY - parRightY;
        if (!(Math.abs(separation) > 1e-9)) {
            throw new IllegalArgumentException("The two parallel dead wheels need different lateral positions "
                    + "(RobotConstants.Localizer.PAR_LEFT_Y_IN and PAR_RIGHT_Y_IN).");
        }
        // dParLeft = dx - parLeftY * dTheta and dParRight = dx - parRightY * dTheta
        double dTheta = (dParRight - dParLeft) / separation;
        out[0] = (parLeftY * dParRight - parRightY * dParLeft) / separation;
        out[1] = dPerp - perpX * dTheta;
        out[2] = dTheta;
    }

    /**
     * Two dead wheels and a heading sensor: the robot's motion from the parallel pod's and perpendicular pod's travel
     * (inches) and the heading change the IMU measured (radians). Writes {dx, dy, dTheta} into {@code out}.
     *
     * @param parY  lateral position of the parallel pod (inches, left positive)
     * @param perpX forward position of the perpendicular pod (inches, forward positive)
     */
    public static void twoWheelTwist(double dPar, double dPerp, double dTheta, double parY, double perpX,
            double[] out) {
        out[0] = dPar + parY * dTheta;
        out[1] = dPerp - perpX * dTheta;
        out[2] = dTheta;
    }

    /**
     * Moves {@code pose} {x, y, heading} (field frame) by a robot-frame motion (dx, dy, dTheta), assuming the robot
     * moved along a constant-curvature arc between the two readings (the pose exponential). Exact for a straight line,
     * a spin in place, and a circular arc, however long the step. The heading is wrapped to [-pi, pi].
     */
    public static void integrate(double[] pose, double dx, double dy, double dTheta) {
        double s;
        double c;
        if (Math.abs(dTheta) < SMALL_TURN) {
            s = 1 - dTheta * dTheta / 6;
            c = dTheta / 2;
        } else {
            s = Math.sin(dTheta) / dTheta;
            c = (1 - Math.cos(dTheta)) / dTheta;
        }
        // the motion in the frame the robot had at the start of the step
        double lx = dx * s - dy * c;
        double ly = dx * c + dy * s;
        double h = pose[2];
        double cos = Math.cos(h);
        double sin = Math.sin(h);
        pose[0] += lx * cos - ly * sin;
        pose[1] += lx * sin + ly * cos;
        pose[2] = wrap(h + dTheta);
    }

    /** Rotates a robot-frame velocity {vx, vy, omega} into the field frame at {@code headingRad}, into {@code out}. */
    public static void toField(double vx, double vy, double omega, double headingRad, double[] out) {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);
        out[0] = vx * cos - vy * sin;
        out[1] = vx * sin + vy * cos;
        out[2] = omega;
    }

    /** Encoder ticks to inches; NaN when ticksPerInch is not a positive number. */
    public static double inches(double ticks, double ticksPerInch) {
        return ticksPerInch > 0 ? ticks / ticksPerInch : Double.NaN;
    }

    /** An angle wrapped to [-pi, pi]. */
    public static double wrap(double rad) {
        if (rad >= -Math.PI && rad <= Math.PI) return rad;
        double r = rad % (2 * Math.PI);
        if (r > Math.PI) r -= 2 * Math.PI;
        if (r < -Math.PI) r += 2 * Math.PI;
        return r;
    }
}
