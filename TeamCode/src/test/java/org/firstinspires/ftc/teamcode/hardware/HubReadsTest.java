package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/** Which hub a device belongs to, and that nothing read from a silent hub is used. */
public class HubReadsTest {
    private final ExampleConstants constants = new ExampleConstants();
    private final FakeHardwareMap hardware = new FakeHardwareMap();
    private boolean answers = true;

    private final HubReads.Source source = new HubReads.Source() {
        @Override
        public boolean read() {
            return answers;
        }
    };

    @Before
    public void setUp() {
        constants.install();
    }

    @After
    public void tearDown() {
        HubReads.close();
        constants.restore();
    }

    private DcMotorEx motor(String name) {
        hardware.motor(name).rawTicks = 50;
        return hardware.map.get(DcMotorEx.class, name);
    }

    @Test
    public void aDeviceFindsItsOwnHub() {
        HubReads similar = new HubReads("the other hub", FakeHardwareMap.HUB + "1", source); // module 21, not module 2
        HubReads its = new HubReads("its hub", FakeHardwareMap.HUB, source);
        HubReads.open(similar, its);
        assertSame(its, HubReads.of(motor("m")));
    }

    @Test
    public void withoutRobotOrOnAnotherHubEveryReadCounts() {
        answers = false;
        assertTrue("no hub is open", HubReads.of(motor("m")).answers());
        HubReads.open(new HubReads("another hub", "somewhere else; module 7", source));
        assertTrue(HubReads.of(motor("m")).answers());
        HubReads.open(new HubReads("its hub", FakeHardwareMap.HUB, source));
        assertFalse("read when it was opened", HubReads.of(motor("m")).answers());
        HubReads.close();
        assertTrue("an OpMode that ended says nothing about the next one", HubReads.of(motor("m")).answers());
    }

    @Test
    public void aWheelOfASilentHubHasNoSpeed() {
        for (String name : new String[]{RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT}) motor(name);
        HubReads hub = new HubReads("its hub", FakeHardwareMap.HUB, source);
        HubReads.open(hub);
        DriveIOHardware io = new DriveIOHardware(hardware.map);
        double[] speeds = new double[4];
        io.readVelocities(speeds);
        for (double s : speeds) assertEquals(0, s, 0);
        answers = false;
        hub.read();
        io.readVelocities(speeds);
        for (double s : speeds) assertTrue(Double.isNaN(s));
    }

    @Test
    public void aDeadWheelOfASilentHubIsABadRead() {
        HubReads hub = new HubReads("Expansion Hub 2", FakeHardwareMap.HUB, source);
        HubReads.open(hub);
        Localizers.Encoder pod = Localizers.motorEncoder(motor("pod"), DcMotorSimple.Direction.FORWARD);
        assertEquals(50, pod.position(), 0);
        answers = false;
        hub.read();
        try {
            pod.position();
            fail("a made-up 0 was used");
        } catch (IllegalStateException e) {
            assertEquals("Expansion Hub 2 does not answer", e.getMessage());
        }
    }
}