// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import com.kinetic.auto.KineticClock;
import com.kinetic.auto.KineticCommands;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxUsbDevice;
import com.qualcomm.hardware.lynx.commands.core.LynxGetBulkInputDataResponse;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.usb.RobotArmingStateNotifier;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIOHardware;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizers;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Constructor;
import java.lang.reflect.Proxy;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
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

    /** A hub of the SDK that is not there: a bulk read gives fake data, or the hub is not armed. */
    private static final class Hub extends LynxModule {
        private boolean fake;
        private ARMINGSTATE state = ARMINGSTATE.ARMED;
        private BulkCachingMode mode;

        Hub() {
            super((LynxUsbDevice) Proxy.newProxyInstance(LynxUsbDevice.class.getClassLoader(),
                    new Class<?>[]{LynxUsbDevice.class}, (proxy, method, args) ->
                            method.getName().equals("getSerialNumber") ? SerialNumber.createFake() : null), 2, true, true);
        }

        /** Its threads need Android. */
        @Override
        protected void startExecutor() {
        }

        @Override
        public BulkData getBulkData() {
            try {
                Constructor<BulkData> c = BulkData.class.getDeclaredConstructor(LynxGetBulkInputDataResponse.class,
                        boolean.class);
                c.setAccessible(true);
                return c.newInstance(null, fake);
            } catch (ReflectiveOperationException e) {
                throw new AssertionError(e);
            }
        }

        @Override
        public ARMINGSTATE getArmingState() {
            return state;
        }

        @Override
        public String getConnectionInfo() {
            return FakeHardwareMap.HUB;
        }

        @Override
        public void setBulkCachingMode(BulkCachingMode mode) {
            this.mode = mode;
        }
    }

    /** The whole way from the SDK's hub to a part. */
    @Test
    public void theHubsOfTheRobotAreAskedWhetherTheyAnswer() {
        Hub module = new Hub();
        hardware.add("Expansion Hub 2", module);
        HubReads[] hubs = HubReads.open(hardware.map);
        assertEquals(1, hubs.length);
        assertEquals("Expansion Hub 2", hubs[0].name());
        assertEquals("one read for the whole loop", LynxModule.BulkCachingMode.MANUAL, module.mode);
        assertSame(hubs[0], HubReads.of(motor("m")));
        assertTrue("a real read", hubs[0].answers());
        module.fake = true;
        hubs[0].read();
        assertFalse("a read that failed", hubs[0].answers());
        module.fake = false;
        hubs[0].read();
        assertTrue("it answers again", hubs[0].answers());
        module.state = RobotArmingStateNotifier.ARMINGSTATE.PRETENDING;
        hubs[0].read();
        assertFalse("the SDK plays a hub whose cable came out", hubs[0].answers());
    }

    /** The flywheel must not spin up without its encoder, and its speed controller starts again afterward. */
    @Test
    public void aFlywheelOfASilentHubGetsNoPower() {
        final double[] wheel = {0, 0, 0}; // ticks, the power, and the speed
        final double[] now = {100};
        KineticCommands.setClock(() -> now[0]);
        Flywheel flywheel = new Flywheel(new Flywheel.FlywheelIO() {
            @Override
            public double positionTicks() {
                return wheel[0];
            }

            @Override
            public double velocityTicksPerSec() {
                return wheel[2];
            }

            @Override
            public double batteryVolts() {
                return 12;
            }

            @Override
            public void setPower(double power) {
                wheel[1] = power;
            }
        });
        try {
            flywheel.spinRpm(3000);
            for (int i = 0; i < 300; i++) { // 2 s, 2 s without the hub, and the first moment after it
                now[0] += 0.02;
                boolean silent = i >= 100 && i < 200;
                wheel[0] = silent ? Double.NaN : i * 10;
                wheel[2] = silent || i == 200 ? 0 : 500; // a hub that starts again gives no speed at first
                flywheel.update();
                assertNull("loop " + i, flywheel.problem());
                if (silent) assertEquals(0, wheel[1], 0);
                else if (i % 100 > 1) assertTrue("loop " + i + ": it spins up", wheel[1] > 0);
            }
        } finally {
            KineticCommands.setClock(null);
        }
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