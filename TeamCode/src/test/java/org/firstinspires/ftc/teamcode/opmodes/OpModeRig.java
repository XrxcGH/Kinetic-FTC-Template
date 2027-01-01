// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.core.AssetLister;
import com.kinetic.core.AssetProvider;
import com.kinetic.core.KineticCore;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.nio.charset.Charset;
import java.util.HashMap;
import java.util.Map;

/**
 * Test helper: runs a whole OpMode (INIT, START, the loop, and STOP) as the Driver Station does, on fake devices with
 * the SDK's own sensor drivers. The Auto Builder files are its own: one auto that drives 24 inches forward from (60, 12),
 * so a team's own paths never change these tests.
 */
final class OpModeRig {
    static final double START_X = 60;
    static final double START_Y = 12;
    private static final int LOOP_MS = 5;
    /** The seconds of a simulated clock, so a busy computer changes nothing. */
    private final double[] nowS;

    final FakeHardwareMap hardware = new FakeHardwareMap();
    final FakeHardwareMap.Motor frontLeft = hardware.motor(RobotConstants.Hardware.FRONT_LEFT);
    final FakeHardwareMap.Motor frontRight = hardware.motor(RobotConstants.Hardware.FRONT_RIGHT);
    final FakeHardwareMap.Motor backLeft = hardware.motor(RobotConstants.Hardware.BACK_LEFT);
    final FakeHardwareMap.Motor backRight = hardware.motor(RobotConstants.Hardware.BACK_RIGHT);
    /** What the Driver Station shows after the last loop. */
    final StringBuilder screen = new StringBuilder();
    private final OpMode opMode;
    Gamepad driver;
    Gamepad operator;

    /** {@code nowS} is what the test gave to {@code KineticCommands.setClock}; every loop adds its time to it. */
    OpModeRig(OpMode opMode, double[] nowS) {
        this.opMode = opMode;
        this.nowS = nowS;
        hardware.battery(12);
        hardware.imu(RobotConstants.Hardware.IMU);
        opMode.hardwareMap = hardware.map;
        driver = opMode.gamepad1 = new Gamepad();
        operator = opMode.gamepad2 = new Gamepad();
        opMode.telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, new InvocationHandler() {
                    @Override
                    public Object invoke(Object proxy, Method method, Object[] args) {
                        if (method.getName().equals("addData") || method.getName().equals("addLine")) {
                            for (Object a : args == null ? new Object[0] : args) screen.append(a).append(' ');
                            screen.append('\n');
                        }
                        return method.getReturnType() == boolean.class ? (Object) false : null;
                    }
                });
    }

    /** INIT, and START at once: the drivers were in a hurry. */
    void initAndStartAtOnce() {
        init();
        start();
    }

    /** INIT, some INIT loops, and START. */
    void initAndStart() {
        init();
        initLoop(10);
        start();
    }

    void start() {
        KineticCore.get().setOpModeState("test", "RUNNING"); // the Robot Controller app says so on the robot
        opMode.start();
    }

    void init() {
        KineticCore.get().setOpModeState("test", "INIT");
        opMode.init();
    }

    void initLoop(int loops) {
        for (int i = 0; i < loops; i++) {
            pause();
            opMode.init_loop();
        }
    }

    void loop(int loops) {
        for (int i = 0; i < loops; i++) {
            pause();
            opMode.loop();
        }
    }

    void stop() {
        opMode.stop();
        KineticCore.get().setOpModeState("test", "STOPPED");
    }

    private void pause() {
        screen.setLength(0);
        nowS[0] += LOOP_MS / 1000.0;
    }

    /** The largest power any drive motor has now. */
    double drivePower() {
        return Math.max(Math.max(Math.abs(frontLeft.power), Math.abs(frontRight.power)),
                Math.max(Math.abs(backLeft.power), Math.abs(backRight.power)));
    }

    // ------------------------------------------------------------------------------------------------ Auto files

    /** Gives the library this rig's Auto Builder files; {@code flip} is the project's allianceFlip. */
    static void installFiles(String flip) {
        installFiles(flip, "mecanum", 90);
    }

    /** As above for another drivetrain, and with the robot facing {@code headingDeg} all the way (at 0 it strafes). */
    static void installFiles(String flip, String drivetrain, int headingDeg) {
        installFiles(flip, drivetrain, headingDeg, 24);
    }

    /** As above, for a leg of this many inches. */
    static void installFiles(String flip, String drivetrain, int headingDeg, double lengthIn) {
        final Map<String, String> files = new HashMap<String, String>();
        if (drivetrain != null) files.put("kinetic/kinetic.project.json", "{\"version\":1,\"frame\":\"pedro\",\"allianceFlip\":\"" + flip
                + "\",\"robot\":{\"drivetrain\":\"" + drivetrain + "\",\"trackWidthIn\":14,\"wheelbaseIn\":13,"
                + "\"wheelDiameterIn\":4.094,\"maxWheelSpeedIn\":66.88,\"motor\":{\"rpm\":312,\"gearRatio\":1}}}");
        files.put("kinetic/paths/Forward.kpath", "{\"version\":1,\"name\":\"Forward\",\"frame\":\"pedro\","
                + "\"waypoints\":[{\"anchor\":{\"x\":60,\"y\":12},\"prevControl\":null,\"nextControl\":"
                + "{\"x\":60,\"y\":" + (12 + lengthIn / 3) + "}},{\"anchor\":{\"x\":60,\"y\":" + (12 + lengthIn)
                + "},\"prevControl\":{\"x\":60,\"y\":" + (12 + lengthIn * 2 / 3) + "},"
                + "\"nextControl\":null}],\"useDefaultConstraints\":true,"
                + "\"idealStartingState\":{\"velocityIn\":0,\"rotationDeg\":" + headingDeg + "},"
                + "\"goalEndState\":{\"velocityIn\":0,\"rotationDeg\":" + headingDeg + "},\"reversed\":false}");
        files.put("kinetic/autos/Forward.kauto", "{\"version\":1,\"name\":\"Forward\",\"startingPose\":null,"
                + "\"resetPose\":true,\"command\":{\"type\":\"sequential\",\"children\":[{\"type\":\"path\","
                + "\"path\":\"Forward\"}]}}");
        KineticCore.get().setAssets(new Files(files));
    }

    static void removeFiles() {
        KineticCore.get().setAssets(null);
    }

    private static final class Files implements AssetProvider, AssetLister {
        private final Map<String, String> files;

        Files(Map<String, String> files) {
            this.files = files;
        }

        @Override
        public byte[] read(String path) {
            String text = files.get(path);
            return text == null ? null : text.getBytes(Charset.forName("UTF-8"));
        }

        @Override
        public String[] list(String dir) {
            StringBuilder names = new StringBuilder();
            for (String f : files.keySet()) {
                if (f.startsWith(dir + "/")) names.append(names.length() > 0 ? "\n" : "").append(f, dir.length() + 1,
                        f.length());
            }
            return names.length() == 0 ? new String[0] : names.toString().split("\n");
        }
    }
}
