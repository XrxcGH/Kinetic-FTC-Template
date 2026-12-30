// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.util;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.RobotConstants.Alliance;

import java.util.Locale;

/**
 * Turns a pose drawn for one alliance into the matching pose for the other, with the same rule the Kinetic Auto Builder
 * and the auto runner use: the project's {@code allianceFlip} in {@code kinetic.project.json} (none, mirrorX, mirrorY,
 * or rotate180), its frame (pedro or ftc), and its field size. The math is {@link KineticFrames}'s; this class adds a
 * no-allocation form for loops, radians, and the "only for the other alliance" check.
 *
 * <p>Poses are {x, y, heading}: x and y in inches in the project's frame, heading in degrees unless a method says
 * radians. Use {@link #fromProject(KineticProject)} (or {@link #fromAutoProject()} on the robot) so a TeleOp target,
 * a starting pose, or a vision landmark flips exactly as the autos do.
 *
 * <p>The template itself does not use it. It is here for your own code.
 */
public final class AllianceFlip {
    private final String flip;
    private final String frame;
    private final double fieldSizeIn;
    private final Alliance drawnFor;

    /**
     * A flip rule: {@code flip} is none, mirrorX, mirrorY, or rotate180 (null or anything else is none); {@code frame}
     * is pedro or ftc (anything but ftc is pedro); {@code fieldSizeIn} is the field's side in inches; poses are drawn
     * for {@code drawnFor}.
     */
    public AllianceFlip(String flip, String frame, double fieldSizeIn, Alliance drawnFor) {
        if (!(fieldSizeIn > 0) || Double.isInfinite(fieldSizeIn)) {
            throw new IllegalArgumentException("Field size must be more than 0 in (got " + fieldSizeIn + ").");
        }
        this.flip = known(flip);
        this.frame = KineticFrames.isFtc(frame) ? KineticFrames.FTC : KineticFrames.PEDRO;
        this.fieldSizeIn = fieldSizeIn;
        this.drawnFor = drawnFor == null ? Alliance.RED : drawnFor;
    }

    /** The rule of a Kinetic project: its allianceFlip, frame, field size, and defaultAlliance. */
    public static AllianceFlip fromProject(KineticProject project) {
        if (project == null) throw new IllegalArgumentException("project is null");
        return new AllianceFlip(project.allianceFlip, project.frame, project.fieldSizeIn,
                "blue".equals(project.defaultAlliance) ? Alliance.BLUE : Alliance.RED);
    }

    /** The rule of the deployed kinetic.project.json (the library's defaults when there is none). Robot only. */
    public static AllianceFlip fromAutoProject() {
        return fromProject(KineticAuto.project());
    }

    /** The Kinetic project's name for an alliance ("red" or "blue"). */
    public static String projectName(Alliance alliance) {
        return alliance == null ? null : alliance.name().toLowerCase(Locale.US);
    }

    public String flip() {
        return flip;
    }

    public String frame() {
        return frame;
    }

    public double fieldSizeIn() {
        return fieldSizeIn;
    }

    /** The alliance the poses are drawn for. */
    public Alliance drawnFor() {
        return drawnFor;
    }

    /** True for mirrorX and mirrorY: a mirror swaps left and right, so turn directions and angle offsets negate. */
    public boolean isMirror() {
        return KineticFrames.isMirror(flip);
    }

    /** True when {@code alliance} is not the drawn alliance and the rule flips (the same test the auto runner uses). */
    public boolean flipsFor(Alliance alliance) {
        return alliance != null && alliance != drawnFor && !"none".equals(flip);
    }

    // ------------------------------------------------------------------------------------------------ always flip

    /** The flipped {x, y, headingDeg} (a new array). */
    public double[] pose(double[] poseDeg) {
        double[] out = new double[3];
        poseInto(poseDeg[0], poseDeg[1], poseDeg[2], out);
        return out;
    }

    /** Writes the flipped pose into {@code out[0..2]} as {x, y, headingDeg}; no allocation. */
    public void poseInto(double x, double y, double headingDeg, double[] out) {
        pointInto(x, y, out);
        out[2] = headingDeg(headingDeg);
    }

    /** Writes the flipped point into {@code out[0..1]}; no allocation. */
    public void pointInto(double x, double y, double[] out) {
        if ("none".equals(flip)) {
            out[0] = x;
            out[1] = y;
            return;
        }
        double s = fieldSizeIn;
        KineticFrames.toPedroInto(frame, s, x, y, out, 0);
        double px = out[0];
        double py = out[1];
        if ("mirrorX".equals(flip) || "rotate180".equals(flip)) px = s - px;
        if ("mirrorY".equals(flip) || "rotate180".equals(flip)) py = s - py;
        KineticFrames.fromPedroInto(frame, s, px, py, out, 0);
    }

    /** The flipped heading in degrees, in (−180, 180] (none returns it unchanged). */
    public double headingDeg(double headingDeg) {
        return KineticFrames.flipRotation(flip, frame, headingDeg);
    }

    /** The flipped heading in radians, in (−π, π] (none returns it unchanged). */
    public double headingRad(double headingRad) {
        if ("none".equals(flip)) return headingRad;
        return Units.wrapRadians(Math.toRadians(headingDeg(Math.toDegrees(headingRad))));
    }

    // ------------------------------------------------------------------------------------------------ per alliance

    /** The pose for {@code alliance}: flipped when {@link #flipsFor(Alliance)}, else a copy. */
    public double[] poseFor(Alliance alliance, double[] poseDeg) {
        double[] out = new double[3];
        poseForInto(alliance, poseDeg[0], poseDeg[1], poseDeg[2], out);
        return out;
    }

    /** Writes the pose for {@code alliance} into {@code out[0..2]}; no allocation. */
    public void poseForInto(Alliance alliance, double x, double y, double headingDeg, double[] out) {
        if (flipsFor(alliance)) {
            poseInto(x, y, headingDeg, out);
        } else {
            out[0] = x;
            out[1] = y;
            out[2] = headingDeg;
        }
    }

    /** The heading for {@code alliance} in degrees. */
    public double headingDegFor(Alliance alliance, double headingDeg) {
        return flipsFor(alliance) ? headingDeg(headingDeg) : headingDeg;
    }

    /** The heading for {@code alliance} in radians. */
    public double headingRadFor(Alliance alliance, double headingRad) {
        return flipsFor(alliance) ? headingRad(headingRad) : headingRad;
    }

    private static String known(String flip) {
        if ("mirrorX".equals(flip) || "mirrorY".equals(flip) || "rotate180".equals(flip)) return flip;
        return "none";
    }
}
