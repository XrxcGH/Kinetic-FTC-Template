package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.RobotState;
import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;

import java.util.Locale;

/**
 * The driver-controlled period. Gamepad 1 drives (field-centric by default, with slow mode); gamepad 2 runs the
 * {@link Superstructure}. Every button comes from {@code RobotConstants.Controls} (docs/CONTROLS.md lists them):
 * <ul>
 *   <li>Driver: left stick drives, right stick x turns; {@code DRIVER_SLOW_MODE} held is slow mode;
 *       {@code DRIVER_RESET_HEADING} makes the robot's current heading forward; {@code DRIVER_TOGGLE_FIELD_CENTRIC}
 *       switches between field-centric and robot-centric driving.</li>
 *   <li>Operator: {@code OPERATOR_INTAKE} intakes, {@code OPERATOR_SCORE} scores, {@code OPERATOR_STOW} stows, and
 *       {@code OPERATOR_EJECT} ejects while held (stow on release).</li>
 * </ul>
 *
 * <p>Each loop: the button edges, then {@link Robot#update()} (every sensor read once), then the drive and the
 * superstructure commands, which the next update sends to the mechanisms. No mechanism moves during INIT.
 */
@TeleOp(name = "TeleOp")
public class TeleOpMain extends OpMode {
    private Robot robot;
    private GamepadEdges driver;
    private GamepadEdges operator;

    @Override
    public void init() {
        robot = Robot.create(hardwareMap);
        driver = new GamepadEdges(gamepad1);
        operator = new GamepadEdges(gamepad2);
        addTelemetry();
    }

    @Override
    public void init_loop() {
        driver.update();
        operator.update();
        robot.update();
        addTelemetry();
    }

    @Override
    public void start() {
        driver.reset();
        operator.reset();
        robot.start(RobotState.Mode.TELEOP);
    }

    @Override
    public void loop() {
        driver.update();
        operator.update();
        robot.update();
        drive(driver, robot.drive(), gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x);
        operate(operator, robot.superstructure());
        addTelemetry();
    }

    @Override
    public void stop() {
        if (robot != null) robot.stop();
    }

    /**
     * The driver's controls: the reset-heading and field-centric buttons, then the sticks (forward and left positive,
     * turning counterclockwise positive), with slow mode while its button is held. The stick values are the SDK's: y
     * reads negative when pushed up and x reads positive when pushed right.
     */
    static void drive(GamepadEdges driver, MecanumDrive drive, double leftX, double leftY, double rightX) {
        if (driver.pressed(RobotConstants.Controls.DRIVER_RESET_HEADING)) drive.resetHeading();
        if (driver.pressed(RobotConstants.Controls.DRIVER_TOGGLE_FIELD_CENTRIC)) drive.toggleFieldCentric();
        boolean slow = driver.held(RobotConstants.Controls.DRIVER_SLOW_MODE);
        drive.drive(-leftY, -leftX, -rightX, slow);
    }

    /** The operator's controls: one press per superstructure command; eject runs while held and stows on release. */
    static void operate(GamepadEdges operator, Superstructure superstructure) {
        if (operator.pressed(RobotConstants.Controls.OPERATOR_INTAKE)) superstructure.intake();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_SCORE)) superstructure.score();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_STOW)) superstructure.stow();
        if (operator.pressed(RobotConstants.Controls.OPERATOR_EJECT)) superstructure.eject();
        if (operator.released(RobotConstants.Controls.OPERATOR_EJECT)
                && superstructure.state() == Superstructure.State.EJECT) {
            superstructure.stow();
        }
    }

    /** The Driver Station lines, sent every loop (telemetry clears after each loop, so a one-time line vanishes). */
    private void addTelemetry() {
        RobotState s = robot.state();
        if (s.mode == RobotState.Mode.INIT) telemetry.addData("Status", "Ready. Press START to drive.");
        if (!robot.offMechanisms().isEmpty()) {
            telemetry.addData("Mechanisms off", robot.offMechanisms() + " (see the Kinetic log)");
        }
        telemetry.addData("Pose", String.format(Locale.US, "x %.1f in, y %.1f in, heading %.1f deg", s.x, s.y,
                Math.toDegrees(s.headingRad)));
        telemetry.addData("Drive", robot.drive().isFieldCentric() ? "field-centric" : "robot-centric");
        telemetry.addData("Superstructure", s.superstructure);
        if (s.heldKnown) telemetry.addData("Held", s.heldCount);
        telemetry.addData("Localizer", robot.localizer().status());
        telemetry.addData("Vision", robot.vision().status());
    }
}
