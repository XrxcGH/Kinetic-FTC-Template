package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticFrames;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.opmodes.VisionCheck;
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
        match.start(RobotState.Mode.TELEOP);
        match.update();
        assertFalse("in a match it gets the odometry's", Double.isNaN(parts.camera.heading));
        match.stop();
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
