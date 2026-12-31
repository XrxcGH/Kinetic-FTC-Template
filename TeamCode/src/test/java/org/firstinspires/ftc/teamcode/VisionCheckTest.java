// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticFrames;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpMain;
import org.firstinspires.ftc.teamcode.opmodes.VisionCheck;
import org.firstinspires.ftc.teamcode.util.GamepadEdges;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** The A button of the "Vision check" OpMode, with a fake camera. */
public class VisionCheckTest {
    private final ExampleConstants constants = new ExampleConstants();
    private FakeRobotParts parts;
    private VisionCheck check;

    @Before
    public void setUp() {
        constants.install();
        RobotConstants.Vision.ENABLED = true;
        parts = new FakeRobotParts(1);
        check = new VisionCheck() {
            @Override
            protected Robot createRobot() {
                return new Robot(parts);
            }
        };
        check.gamepad1 = new Gamepad();
        check.telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, new InvocationHandler() {
                    @Override
                    public Object invoke(Object proxy, Method method, Object[] args) {
                        return method.getReturnType() == boolean.class ? (Object) false : null;
                    }
                });
        check.init();
        check.init_loop();
    }

    @After
    public void tearDown() {
        check.stop();
        constants.restore();
    }

    private void press(boolean a) {
        check.gamepad1.a = a;
        check.init_loop();
    }

    /** The odometry starts at 0 wherever the robot faces, so a Limelight may not take its heading from it. */
    @Test
    public void theCameraMeasuresTheHeadingItself() {
        assertTrue(Double.isNaN(parts.camera.heading));
        press(true);
        assertTrue(Double.isNaN(parts.camera.heading));
        Robot match = new Robot(parts);
        match.setPose(10, 20, 0.5);
        match.start(RobotState.Mode.TELEOP);
        match.update();
        assertFalse("in a match it gets the odometry's", Double.isNaN(parts.camera.heading));
        match.stop();
    }

    /** Without an auto, TeleOp's odometry counts from where the robot stood, so it is no heading on the field. */
    @Test
    public void withoutAPoseTheCameraIsNotToldAHeading() {
        boolean fusion = RobotConstants.Vision.FUSION_ENABLED;
        for (int run = 0; run < 6; run++) {
            RobotConstants.Vision.FUSION_ENABLED = run % 2 == 1;
            parts = new FakeRobotParts(1);
            parts.camera.sees = new double[]{-51, -51, Math.toRadians(run / 2 * 90)};
            Robot match = new Robot(parts);
            match.start(RobotState.Mode.TELEOP);
            for (int i = 0; i < 10; i++) {
                match.update();
                assertTrue("run " + run + ", loop " + i, Double.isNaN(parts.camera.heading));
            }
            // the same pose again, as TeleOp sets it after a lost position sensor, is still no place on the field
            resetHeadingWithALostPose(match);
            match.update();
            assertTrue("after the sensor came back", Double.isNaN(parts.camera.heading));
            match.stop();
        }
        RobotConstants.Vision.FUSION_ENABLED = fusion;
    }

    /** The pose that an auto leaves, handed to TeleOp, is one on the field, until the position sensor is lost. */
    @Test
    public void aHandedOverPoseIsToldToTheCameraUntilTheSensorIsLost() {
        Robot match = new Robot(parts);
        String frame = KineticAuto.project().frame;
        double heading = Math.toRadians(KineticFrames.convertRotation("ftc", frame, 90));
        match.setPose(10, 20, heading);
        match.start(RobotState.Mode.TELEOP);
        match.update();
        assertEquals(90, parts.camera.heading, 1e-6);
        resetHeadingWithALostPose(match);
        match.update();
        assertTrue("the robot may have turned meanwhile", Double.isNaN(parts.camera.heading));
        match.setPose(10, 20, heading);
        match.update();
        assertEquals("a pose that is set again is on the field", 90, parts.camera.heading, 1e-6);
        match.stop();
    }

    private void resetHeadingWithALostPose(Robot match) {
        Gamepad pad = new Gamepad();
        GamepadEdges driver = new GamepadEdges(pad);
        driver.update();
        pad.back = true;
        driver.update();
        parts.localizer.lost = true;
        int before = parts.localizer.setPoses;
        try {
            Method m = TeleOpMain.class.getDeclaredMethod("findPoseAgain", GamepadEdges.class, Robot.class);
            m.setAccessible(true);
            m.invoke(null, driver, match);
        } catch (ReflectiveOperationException e) {
            throw new AssertionError(e);
        }
        assertEquals("the pose was set again", before + 1, parts.localizer.setPoses);
        parts.localizer.lost = false;
    }

    /** Everything that the screen shows from now on. */
    private StringBuilder screen() {
        check.stop();
        final StringBuilder screen = new StringBuilder();
        check.telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, new InvocationHandler() {
                    @Override
                    public Object invoke(Object proxy, Method method, Object[] args) {
                        for (Object a : args == null ? new Object[0] : args) {
                            screen.append(a instanceof Object[] ? "" : a).append(' ');
                        }
                        return method.getReturnType() == boolean.class ? (Object) false : null;
                    }
                });
        return screen;
    }

    /** This season's tags: the camera sees them, and the SDK has no place on the field for them. */
    @Test
    public void theScreenSaysWhyAWebcamGivesNoPose() {
        StringBuilder screen = screen();
        String why = "the FTC SDK does not say where these tags are on the field";
        check.init_loop();
        assertFalse("no tag in view", screen.toString().contains(why));
        parts.camera.seesUnplacedTag = true;
        check.init_loop();
        assertTrue(screen.toString(), screen.toString().contains("Vision pose none: " + why));
        screen.setLength(0);
        parts.camera.sees = new double[]{10, 20, 0.5};
        check.init_loop();
        assertFalse(screen.toString(), screen.toString().contains(why));
    }

    @Test
    public void theScreenShowsTheLocalizersStatus() {
        StringBuilder screen = screen();
        parts.localizer.lost = true;
        check.init_loop();
        assertTrue(screen.toString(), screen.toString().contains("Localizer " + parts.localizer.status()));
    }

    @Test
    public void theScreenShowsAHubThatDoesNotAnswer() {
        StringBuilder screen = screen();
        parts.hubs[0].answers = false;
        check.init_loop();
        assertTrue(screen.toString(), screen.toString().contains("Hub problem "));
    }

    @Test
    public void withoutACameraPoseAChangesNothing() {
        int before = parts.localizer.setPoses;
        press(true);
        press(false);
        press(true);
        parts.camera.sees = new double[]{10, 20, 0};
        press(true); // still held from before the tag came into view
        assertEquals(before, parts.localizer.setPoses);
    }

    @Test
    public void aSetsTheOdometryToTheCameraPoseOnce() {
        int before = parts.localizer.setPoses;
        parts.camera.sees = new double[]{10, 20, 0.5};
        press(false);
        assertEquals("not by itself", before, parts.localizer.setPoses);
        press(true);
        String frame = KineticAuto.project().frame;
        double[] xy = KineticFrames.convertPoint("ftc", frame, KineticAuto.project().fieldSizeIn, 10, 20);
        double heading = Math.toRadians(KineticFrames.convertRotation("ftc", frame, Math.toDegrees(0.5)));
        double[] expected = {xy[0], xy[1], heading};
        assertEquals(before + 1, parts.localizer.setPoses);
        assertArrayEquals(expected, parts.localizer.pose, 1e-6);

        parts.camera.sees = new double[]{40, 20, 0.5};
        for (int i = 0; i < 5; i++) press(true);
        assertEquals("holding it sets it once", before + 1, parts.localizer.setPoses);
        assertArrayEquals(expected, parts.localizer.pose, 1e-6);
        press(false);
        press(true);
        assertEquals("a new press sets it again", before + 2, parts.localizer.setPoses);
    }
}
