// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.kinetic.auto.KineticCommand;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

/**
 * Flywheel on a fake FlywheelIO: setpoint selection (live tuned, clamped to MAX_RPM), RPM readouts through the gear
 * ratio, the speed ramp, at speed within the tolerance, the RPM gains converted for the controller, and stop.
 */
public class FlywheelControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** A flywheel whose speed the test sets by hand. */
    static final class FakeFlywheelIO implements Flywheel.FlywheelIO {
        double positionTicks;
        double velocityTicksPerSec;
        double volts = 12.0;
        double power;

        @Override
        public double positionTicks() {
            return positionTicks;
        }

        @Override
        public double velocityTicksPerSec() {
            return velocityTicksPerSec;
        }

        @Override
        public double batteryVolts() {
            return volts;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    private TestClock clock;
    private FakeFlywheelIO io;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new TestClock().install();
        constants.install();
        io = new FakeFlywheelIO();
    }

    @After
    public void tearDown() {
        constants.restore();
        TestClock.uninstall();
    }

    /** Encoder ticks per second for this wheel speed. */
    private static double ticksPerSec(double wheelRpm) {
        return wheelRpm / 60 * RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV
                * RobotConstants.Mechanisms.Flywheel.GEAR_RATIO;
    }

    /** One loop with the wheel spinning at {@code wheelRpm}. */
    private void step(Flywheel f, double wheelRpm) {
        clock.advance(DT);
        io.velocityTicksPerSec = ticksPerSec(wheelRpm);
        io.positionTicks += io.velocityTicksPerSec * DT;
        f.update();
    }

    /** The wheel follows its volts: 0.002 V per RPM, about a second to get up to speed; returns the highest speed. */
    private double spin(Flywheel f, double seconds, double[] rpm, double encoder) {
        double highest = 0;
        for (double t = 0; t < seconds; t += DT) {
            rpm[0] += (io.power * 12 / 0.002 - rpm[0]) * DT;
            highest = Math.max(highest, Math.abs(rpm[0]));
            step(f, rpm[0] * encoder);
        }
        return highest;
    }

    @Test
    public void aDeadOrBackwardEncoderStopsTheWheel() {
        for (int encoder = -1; encoder <= 0; encoder++) {
            io = new FakeFlywheelIO();
            Flywheel f = new Flywheel(io);
            double[] rpm = new double[1];
            f.spinRpm(3000);
            double highest = spin(f, 4, rpm, encoder);
            assertEquals(0, io.power, 0);
            assertTrue("it reached " + highest, highest < 3500);
            assertTrue(f.problem(), f.problem().contains(encoder == 0 ? "did not count" : "counts the wrong way"));
            assertFalse(f.atSpeed());
            f.tryAgain();
            assertNull(f.problem());
            assertEquals("it does not spin by itself", 0, spin(f, 0.1, new double[1], 1), 0);
        }
    }

    @Test
    public void aHealthyWheelIsNeverSwitchedOff() {
        Flywheel f = new Flywheel(io);
        double[] rpm = new double[1];
        for (double target : new double[]{3000, 1000, -3000, 3000, 0, 200, -5000}) {
            f.spinRpm(target);
            spin(f, 5, rpm, 1);
            assertNull("at " + target, f.problem());
        }
        f.spinRpm(3000);
        spin(f, 5, rpm, 1);
        spin(f, 3, rpm, 0); // the encoder drops out while it spins
        assertTrue(f.problem() != null);
    }

    @Test
    public void setpointsAreSelectedFollowedLiveAndClamped() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        step(f, 0);
        assertSame(Flywheel.Setpoint.SHOT, f.setpoint());
        assertEquals(RobotConstants.Mechanisms.Flywheel.SHOT_RPM, f.targetRpm(), EPS);
        assertEquals("the controller works in rev/s", RobotConstants.Mechanisms.Flywheel.SHOT_RPM / 60,
                f.control().goal(), EPS);

        RobotConstants.Mechanisms.Flywheel.SHOT_RPM = 3500; // tuned live
        step(f, 0);
        assertEquals(3500, f.targetRpm(), EPS);

        f.spin(Flywheel.Setpoint.IDLE);
        assertEquals(RobotConstants.Mechanisms.Flywheel.IDLE_RPM, f.targetRpm(), EPS);

        f.spinRpm(1e6);
        assertNull(f.setpoint());
        assertEquals("clamped to MAX_RPM", RobotConstants.Mechanisms.Flywheel.MAX_RPM, f.targetRpm(), EPS);
        f.spinRpm(-1e6);
        assertEquals(-RobotConstants.Mechanisms.Flywheel.MAX_RPM, f.targetRpm(), EPS);
    }

    @Test
    public void rpmReadsTheWheelThroughTheGearRatio() {
        RobotConstants.Mechanisms.Flywheel.GEAR_RATIO = 0.5; // geared up: the wheel turns twice per motor turn
        Flywheel f = new Flywheel(io);
        step(f, 3000);
        assertEquals(3000, f.rpm(), 1e-6);
        assertEquals("half the motor ticks of a direct drive",
                3000.0 / 60 * RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV / 2, io.velocityTicksPerSec, 1e-9);

        RobotConstants.Mechanisms.Flywheel.GEAR_RATIO = 2.0; // geared down: two motor turns per wheel turn
        Flywheel down = new Flywheel(io);
        step(down, 3000);
        assertEquals(3000, down.rpm(), 1e-6);
        assertEquals("twice the motor ticks of a direct drive, as Drive.GEAR_RATIO = 2 means",
                3000.0 / 60 * RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV * 2, io.velocityTicksPerSec, 1e-9);
    }

    @Test
    public void atSpeedOnlyAfterTheRampAndWithinTheTolerance() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        double target = RobotConstants.Mechanisms.Flywheel.SHOT_RPM;
        step(f, 0); // the ramp starts from the measured speed
        assertFalse(f.atSpeed());
        step(f, target); // the wheel is (somehow) at speed already, but the ramp is not
        assertFalse("the ramp has not reached the target", f.atSpeed());
        double rampS = target / RobotConstants.Mechanisms.Flywheel.RAMP_RPM_PER_S;
        for (double t = 0; t < rampS + 0.1; t += DT) step(f, target);
        assertTrue(f.atSpeed());
        assertTrue(f.command(Flywheel.Setpoint.SHOT).isFinished());

        step(f, target - 2 * RobotConstants.Mechanisms.Flywheel.TOLERANCE_RPM);
        assertFalse("too slow", f.atSpeed());
        step(f, target + 2 * RobotConstants.Mechanisms.Flywheel.TOLERANCE_RPM);
        assertFalse("too fast", f.atSpeed());
        step(f, target + 0.5 * RobotConstants.Mechanisms.Flywheel.TOLERANCE_RPM);
        assertTrue(f.atSpeed());
    }

    @Test
    public void aNewSpeedIsNotAtSpeedOnTheLastOne() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        double target = RobotConstants.Mechanisms.Flywheel.SHOT_RPM;
        for (double t = 0; t < 2; t += DT) step(f, target);
        assertTrue(f.atSpeed());
        // the auto runner calls initialize() and isFinished() in the same loop, before the flywheel's update()
        KineticCommand idle = f.command(Flywheel.Setpoint.IDLE);
        idle.initialize();
        assertFalse("the wheel has not slowed to the new speed", idle.isFinished());
        assertEquals(RobotConstants.Mechanisms.Flywheel.IDLE_RPM / 60, f.control().goal(), EPS);
    }

    @Test
    public void rpmGainsAreConvertedForTheController() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        double target = RobotConstants.Mechanisms.Flywheel.SHOT_RPM;
        for (double t = 0; t < 2; t += DT) step(f, target);
        // at speed, steady: volts = kS + kV x RPM (no error, no acceleration)
        double volts = RobotConstants.Mechanisms.Flywheel.KS + RobotConstants.Mechanisms.Flywheel.KV * target;
        assertEquals(volts / io.volts, io.power, 1e-6);
        assertEquals(volts, f.control().appliedVolts(), 1e-6);
    }

    @Test
    public void spinUpIsRamped() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        step(f, 0);
        step(f, 0);
        double rampStep = RobotConstants.Mechanisms.Flywheel.RAMP_RPM_PER_S * DT / 60;
        assertTrue("the reference moves at most one ramp step per loop",
                f.control().setpoint() <= 2 * rampStep + EPS);
        assertTrue(io.power > 0);
        assertTrue(io.power <= RobotConstants.Mechanisms.Flywheel.MAX_POWER + EPS);
    }

    /** The wheel slows down while its hub is silent. Then the ramp starts at the speed it has, not at the old one. */
    @Test
    public void afterASilenceTheRampStartsAtTheRealSpeed() {
        Flywheel f = new Flywheel(io);
        f.spinRpm(3000);
        for (double t = 0; t < 2; t += DT) step(f, 3000);
        double atSpeed = io.power;
        double count = io.positionTicks;
        io.positionTicks = Double.NaN;
        for (double t = 0; t < 1; t += DT) step(f, 0);
        assertEquals(0, io.power, 0);
        io.positionTicks = count;
        for (int i = 0; i < 2; i++) step(f, 1000);
        assertTrue(io.power + " after " + atSpeed, io.power > 0 && io.power < atSpeed);
        assertTrue(f.control().setpoint() * 60 < 2000);
    }

    @Test
    public void stopLetsTheWheelCoast() {
        Flywheel f = new Flywheel(io);
        f.spin(Flywheel.Setpoint.SHOT);
        for (int i = 0; i < 10; i++) step(f, 1000);
        assertTrue(io.power > 0);
        f.stop();
        assertEquals(0, io.power, EPS);
        step(f, 900);
        assertEquals("no braking power while it coasts", 0, io.power, EPS);
        assertFalse(f.atSpeed());
        assertTrue(Double.isNaN(f.targetRpm()));
    }
}
