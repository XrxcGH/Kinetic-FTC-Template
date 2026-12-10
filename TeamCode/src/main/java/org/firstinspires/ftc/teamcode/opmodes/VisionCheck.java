package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.KineticPoseEstimator;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionIO;

import java.util.Locale;

/**
 * Checks the AprilTag camera on the Driver Station: the camera's status, the tags it sees, the robot pose it measures,
 * and the fused pose next to the odometry pose. Point the camera at a tag and compare. Nothing moves: the drive and the
 * mechanisms stay still for the whole OpMode.
 *
 * <p>This is the template's only check OpMode. For the rest of the robot, Kinetic has its own: {@link #ROBOT_CHECK}
 * names where.
 */
@TeleOp(name = "Vision check", group = "Diagnostics")
public class VisionCheck extends OpMode {
    /** Where the rest of the robot is checked (one line; it names Kinetic's Robot Check once that ships). */
    static final String ROBOT_CHECK = "To check the rest of the robot, open Hardware > Robot health in the Kinetic "
            + "app, and test each device with the Device Tester.";

    private Robot robot;

    @Override
    public void init() {
        robot = Robot.create(hardwareMap);
    }

    @Override
    public void init_loop() {
        robot.update();
        show();
    }

    @Override
    public void loop() {
        robot.update();
        show();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }

    private void show() {
        Vision vision = robot.vision();
        if (!vision.enabled()) {
            telemetry.addData("Camera", RobotConstants.Vision.ENABLED ? vision.status()
                    : "off: set RobotConstants.Vision.ENABLED to true to check it");
            telemetry.addLine(ROBOT_CHECK);
            return;
        }
        VisionIO.Inputs in = vision.inputs();
        telemetry.addData("Camera", vision.backend() + ", " + vision.status());
        telemetry.addData("Tags seen", tags(in));
        telemetry.addData("Vision pose", in.valid && in.hasPose
                ? pose(in.x, in.y, in.headingRad) + " (" + in.frame + " frame, " + in.poseTagCount + " tags)"
                : "none");
        KineticPoseEstimator estimator = vision.estimator();
        if (estimator != null) telemetry.addData("Fused pose", pose(estimator.x(), estimator.y(), estimator.heading()));
        RobotState s = robot.state();
        telemetry.addData("Odometry pose", pose(s.x, s.y, s.headingRad));
        int decision = vision.lastDecision();
        telemetry.addData("Last camera pose", decision < 0 ? "none yet" : KineticPoseEstimator.reasonName(decision));
        telemetry.addData("Pose fusion", RobotConstants.Vision.FUSION_ENABLED
                ? "on: accepted poses correct the localizer"
                : "off: the Kinetic app compares the fused pose with odometry");
        telemetry.addLine(ROBOT_CHECK);
    }

    /** The tag ids in view, for example "3 tags: 12, 14, 15", or "none". */
    static String tags(VisionIO.Inputs in) {
        if (!in.valid || in.tagIdCount <= 0) return "none";
        StringBuilder b = new StringBuilder();
        b.append(in.tagCount).append(in.tagCount == 1 ? " tag: " : " tags: ");
        for (int i = 0; i < in.tagIdCount; i++) {
            if (i > 0) b.append(", ");
            b.append(in.tagIds[i]);
        }
        return b.toString();
    }

    private static String pose(double x, double y, double headingRad) {
        return String.format(Locale.US, "x %.1f in, y %.1f in, heading %.1f deg", x, y, Math.toDegrees(headingRad));
    }
}
