package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.usb.RobotArmingStateNotifier;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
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

        // and the other way around: a switch on module 21, with module 2 listed first
        FakeHardwareMap.Input input = hardware.input("switch");
        input.hub = FakeHardwareMap.HUB + "1";
        HubReads.open(its, similar);
        assertSame(similar, HubReads.of(hardware.map.get(DigitalChannel.class, "switch")));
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

    /** The one line that decides whether a hub answers. */
    @Test
    public void onlyARealReadOfAnArmedHubCounts() {
        for (RobotArmingStateNotifier.ARMINGSTATE state : RobotArmingStateNotifier.ARMINGSTATE.values()) {
            assertFalse("a failed read, " + state, HubReads.isReal(true, state));
            assertEquals("" + state, state == RobotArmingStateNotifier.ARMINGSTATE.ARMED, HubReads.isReal(false, state));
        }
        assertFalse(HubReads.isReal(false, null));
    }

    /** The switch and its motor can be on two hubs. A silent hub reads 0, which can mean "pressed". */
    @Test
    public void aSwitchOfASilentHubIsNotPressed() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = false;
        RobotConstants.Mechanisms.Lift.LIMIT_PRESSED_STATE = RobotConstants.Mechanisms.Arm.LIMIT_PRESSED_STATE = false;
        motor(RobotConstants.Hardware.LIFT_LEFT);
        motor(RobotConstants.Hardware.ARM);
        hardware.battery(12);
        for (String name : new String[]{RobotConstants.Hardware.LIFT_LIMIT, RobotConstants.Hardware.ARM_LIMIT}) {
            hardware.input(name).hub = "another hub; module 5";
        }
        HubReads other = new HubReads("the switches' hub", "another hub; module 5", source);
        HubReads.open(other);
        Lift.LiftIOHardware lift = new Lift.LiftIOHardware(hardware.map);
        Arm.ArmIOHardware arm = new Arm.ArmIOHardware(hardware.map);
        Arm.ArmInputs in = new Arm.ArmInputs();
        arm.updateInputs(in);
        assertTrue(lift.limitPressed() && in.limitPressed);
        answers = false;
        other.read();
        arm.updateInputs(in);
        assertFalse(lift.limitPressed());
        assertFalse(in.limitPressed);
    }

    /** The hub sends the speed in 16 bits, so a fast encoder seems to turn the other way. */
    @Test
    public void aFastEncoderKeepsItsSign() {
        final double[] now = {100};
        KineticCommands.setClock(new KineticClock() {
            @Override
            public double nowS() {
                return now[0];
            }
        });
        try {
            for (double real : new double[]{40000, -40000, 1000, 0, -32000}) {
                FakeHardwareMap.Motor m = hardware.motor("pod");
                Localizers.Encoder pod = Localizers.motorEncoder(hardware.map.get(DcMotorEx.class, "pod"),
                        DcMotorSimple.Direction.REVERSE);
                m.rawTicksPerS = real > 32767 ? real - 65536 : real < -32768 ? real + 65536 : real;
                for (int i = 0; i < 5; i++) {
                    now[0] += 0.02;
                    m.rawTicks += real * 0.02;
                    pod.position();
                }
                assertEquals(-real, pod.velocity(), 1);
            }
        } finally {
            KineticCommands.setClock(null);
        }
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