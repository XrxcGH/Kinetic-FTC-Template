package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.Kinetic;
import com.kinetic.auto.KineticAuto;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakePinpoint;
import org.firstinspires.ftc.teamcode.PoseHandoff;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** AutoMain and TeleOpMain from INIT to STOP on fake devices ({@link OpModeRig}), with the real Robot inside. */
public class OpModeRunTest {
    private final ExampleConstants constants = new ExampleConstants();
    private OpModeRig rig;
    private FakePinpoint pinpoint;

    @Before
    public void setUp() {
        constants.install();
        OpModeRig.installFiles("mirrorX");
        KineticCommands.setClock(null);
        KineticAuto.reset();
        Kinetic.setAlliance(null);
        PoseHandoff.clear();
    }

    @After
    public void tearDown() {
        if (rig != null) rig.stop();
        KineticAuto.reset();
        OpModeRig.removeFiles();
        KineticAuto.reset();
        Kinetic.setAlliance(null);
        Kinetic.setDriveMode(Kinetic.DriveMode.ROBOT);
        PoseHandoff.clear();
        constants.restore();
    }

    private AutoMain auto() {
        AutoMain auto = new AutoMain();
        rig = new OpModeRig(auto);
        pinpoint = rig.hardware.pinpoint(RobotConstants.Hardware.PINPOINT);
        return auto;
    }

    /** Runs loops until the drive moves (at most about a second). */
    private void untilDriving() {
        for (int i = 0; i < 200 && rig.drivePower() < 0.05; i++) rig.loop(1);
        assertTrue("the auto drives; the Driver Station shows:\n" + rig.screen, rig.drivePower() >= 0.05);
    }

    @Test
    public void theAutoDrivesForwardAndHandsItsPoseToTeleOp() {
        auto();
        rig.initAndStart();
        assertEquals("the starting pose reaches the Pinpoint", OpModeRig.START_X * 25.4, pinpoint.xMm, 0.1);
        untilDriving();
        assertTrue(rig.frontLeft.power > 0 && rig.frontRight.power > 0 && rig.backLeft.power > 0
                && rig.backRight.power > 0);
        pinpoint.pose(60.5, 14, Math.PI / 2);
        rig.loop(1);
        rig.stop();
        assertEquals("stopped", 0, rig.drivePower(), 0);
        double[] pose = new double[3];
        assertTrue(PoseHandoff.take(KineticCommands.nowS(), pose));
        assertEquals("the pose as measured, not mirrored", 60.5, pose[0], 0.01);
        assertEquals(14, pose[1], 0.01);
        assertEquals(Math.PI / 2, pose[2], 0.01);
    }

    @Test
    public void aPinpointThatDropsOutStopsTheAuto() {
        for (int fault = 0; fault < 4; fault++) {
            setUp();
            auto();
            rig.initAndStart();
            untilDriving();
            if (fault == 0) pinpoint.unplugged = true;
            if (fault == 1) pinpoint.throwing = true;
            if (fault == 2) pinpoint.xMm = Float.NaN;
            if (fault == 3) {
                // frozen: the same good-looking pose while the wheels roll
                rig.frontLeft.rawTicksPerS = 1500;
                rig.frontRight.rawTicksPerS = 1500;
                rig.backLeft.rawTicksPerS = 1500;
                rig.backRight.rawTicksPerS = 1500;
            }
            rig.loop(60);
            assertEquals("fault " + fault + ": the drive stands", 0, rig.drivePower(), 0);
            assertEquals("not finished", "error", KineticAuto.status());
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("does not know where it is"));
            assertTrue(rig.screen.toString(), rig.screen.toString().contains("POSE LOST: "));

            pinpoint.unplugged = false;
            pinpoint.throwing = false;
            pinpoint.pose(60, 20, Math.PI / 2);
            rig.loop(40);
            assertEquals("fault " + fault + ": it never drives off again by itself", 0, rig.drivePower(), 0);
            rig.stop();
            assertFalse("a lost pose is not handed to TeleOp", PoseHandoff.take(KineticCommands.nowS(),
                    new double[3]));
        }
    }

    @Test
    public void anAutoDoesNotStartWithoutAnAnsweringPinpoint() {
        auto();
        pinpoint.unplugged = true;
        rig.initAndStart();
        for (int i = 0; i < 40; i++) {
            rig.loop(1);
            assertEquals(0, rig.drivePower(), 0);
        }
        assertEquals("error", KineticAuto.status());
    }
}
