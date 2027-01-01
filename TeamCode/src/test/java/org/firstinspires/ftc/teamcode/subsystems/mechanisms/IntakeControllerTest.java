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
 * Intake on a fake IntakeIO: setpoint selection (live tuned), the MAX_POWER cap, the piece sensor switching IN to HOLD,
 * when the auto commands finish with and without a sensor, and stop.
 */
public class IntakeControllerTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    /** Rollers and a piece sensor the test sets by hand. */
    static final class FakeIntakeIO implements Intake.IntakeIO {
        double power;
        double distanceCm = Double.NaN;
        double volts = 12.0;
        int reads;

        @Override
        public void setPower(double p) {
            power = p;
        }

        @Override
        public double pieceDistanceCm() {
            reads++;
            return distanceCm;
        }

        @Override
        public double batteryVolts() {
            return volts;
        }
    }

    private TestClock clock;
    private FakeIntakeIO io;
    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        clock = new TestClock().install();
        constants.install();
        io = new FakeIntakeIO();
    }

    @After
    public void tearDown() {
        constants.restore();
        TestClock.uninstall();
    }

    private void step(Intake intake) {
        clock.advance(DT);
        intake.update();
    }

    @Test
    public void setpointsSendTheirPowers() {
        Intake intake = new Intake(io);
        step(intake);
        assertEquals("stopped until told to run", 0, io.power, EPS);
        intake.run(Intake.Setpoint.IN);
        step(intake);
        assertEquals(RobotConstants.Mechanisms.Intake.IN_POWER, io.power, EPS);
        intake.run(Intake.Setpoint.OUT);
        step(intake);
        assertEquals(RobotConstants.Mechanisms.Intake.OUT_POWER, io.power, EPS);
        intake.run(Intake.Setpoint.HOLD);
        step(intake);
        assertEquals(RobotConstants.Mechanisms.Intake.HOLD_POWER, io.power, EPS);

        intake.run(Intake.Setpoint.IN);
        RobotConstants.Mechanisms.Intake.IN_POWER = 0.7; // tuned live
        step(intake);
        assertEquals(0.7, io.power, EPS);
    }

    @Test
    public void powerIsCappedAtMaxPower() {
        RobotConstants.Mechanisms.Intake.MAX_POWER = 0.5;
        Intake intake = new Intake(io);
        intake.run(Intake.Setpoint.IN);
        step(intake);
        assertEquals(0.5, io.power, EPS);
        intake.run(Intake.Setpoint.OUT);
        step(intake);
        assertEquals(Math.max(-0.5, RobotConstants.Mechanisms.Intake.OUT_POWER), io.power, EPS);
    }

    /** The sensor makes the whole robot wait, so it is read only sometimes; long enough for its next reading. */
    private void untilTheNextRead(Intake intake) {
        for (double t = 0; t < Intake.READ_EVERY_S + DT; t += DT) step(intake);
    }

    @Test
    public void theSensorIsNotReadInEveryLoop() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        for (double t = 0; t < 2; t += DT) step(intake);
        assertTrue(io.reads + " reads in 2 s", io.reads >= 15 && io.reads <= 21);
    }

    /** The piece just left, and the last reading still says that it is there. */
    @Test
    public void aNewIntakeForgetsTheLastReading() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        intake.run(Intake.Setpoint.OUT);
        step(intake);
        io.distanceCm = Double.NaN;
        intake.run(Intake.Setpoint.IN);
        step(intake);
        assertSame(Intake.Setpoint.IN, intake.setpoint());
        assertFalse(intake.hasPiece());
    }

    /** A command asks whether it is done before the sensor was read again. */
    @Test
    public void anIntakeCommandWaitsForANewReading() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        step(intake);
        KineticCommand in = intake.command(Intake.Setpoint.IN);
        in.initialize();
        assertFalse(in.isFinished());
        step(intake);
        untilTheNextRead(intake);
        assertTrue(in.isFinished());
    }

    /** INTAKE right after an eject or a shot: the last piece still passes the sensor for a moment. */
    @Test
    public void aPieceThatIsLeavingDoesNotEndIntake() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        intake.run(Intake.Setpoint.IN);
        step(intake);
        step(intake);
        io.distanceCm = Double.NaN;
        untilTheNextRead(intake);
        assertSame(Intake.Setpoint.IN, intake.setpoint());
        assertFalse(intake.hasPiece());
    }

    /** Only IN changes by itself: with a piece at the sensor, OUT goes on, and a stopped intake stays stopped. */
    @Test
    public void aPieceDoesNotStartOrChangeTheOtherSetpoints() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        for (int i = 0; i < 3; i++) untilTheNextRead(intake);
        assertNull(intake.setpoint());
        intake.run(Intake.Setpoint.OUT);
        for (int i = 0; i < 3; i++) untilTheNextRead(intake);
        assertSame(Intake.Setpoint.OUT, intake.setpoint());
    }

    /** INTAKE soon after SCORE (HOLD) or EJECT (OUT): the first reading can still see the piece that is on its way out. */
    @Test
    public void aLeavingPieceDoesNotEndANewIntake() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        for (Intake.Setpoint before : new Intake.Setpoint[]{Intake.Setpoint.HOLD, Intake.Setpoint.OUT}) {
            Intake intake = new Intake(io);
            io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
            intake.run(Intake.Setpoint.IN);
            for (int i = 0; i < 2; i++) untilTheNextRead(intake);
            assertTrue(intake.hasPiece());
            intake.run(before);
            // SCORE takes a while. EJECT can be a short press
            for (int i = 0; i < (before == Intake.Setpoint.HOLD ? 6 : 1); i++) untilTheNextRead(intake);

            intake.run(Intake.Setpoint.IN);
            step(intake);
            assertTrue("the piece is still there", intake.hasPiece());
            io.distanceCm = Double.NaN;
            for (int i = 0; i < 3; i++) untilTheNextRead(intake);
            assertSame("after " + before, Intake.Setpoint.IN, intake.setpoint());
        }
    }

    /** A button of your own that calls run(IN) in every loop: it takes a piece in, and then it only holds it. */
    @Test
    public void runningInInEveryLoopHoldsAPiece() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        for (int i = 0; i < 100; i++) {
            intake.run(Intake.Setpoint.IN);
            step(intake);
            if (i > 10) assertEquals("loop " + i, RobotConstants.Mechanisms.Intake.HOLD_POWER, io.power, EPS);
        }
        assertSame(Intake.Setpoint.HOLD, intake.setpoint());
        assertTrue("the robot waits for each reading: " + io.reads + " in 2 s", io.reads <= 22);

        for (int i = 0; i < 100; i++) { // slow loops
            intake.run(Intake.Setpoint.IN);
            clock.advance(Intake.READ_EVERY_S);
            intake.update();
            assertEquals("slow loop " + i, RobotConstants.Mechanisms.Intake.HOLD_POWER, io.power, EPS);
        }
        io.distanceCm = Double.NaN;
        for (int i = 0; i < 20; i++) {
            intake.run(Intake.Setpoint.IN);
            step(intake);
        }
        assertSame("the piece is gone, so it looks for the next one", Intake.Setpoint.IN, intake.setpoint());
    }

    /** Only run(IN) counts as the same IN: a HOLD just before the new IN does not make it an old one. */
    @Test
    public void aHoldJustBeforeANewIntakeDoesNotEndIt() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        intake.run(Intake.Setpoint.IN);
        for (int i = 0; i < 6; i++) untilTheNextRead(intake);
        intake.run(Intake.Setpoint.HOLD);
        for (double t = 0; t < 0.3; t += DT) step(intake);

        intake.run(Intake.Setpoint.IN);
        step(intake);
        assertTrue("the piece is still there", intake.hasPiece());
        io.distanceCm = Double.NaN;
        for (int i = 0; i < 3; i++) untilTheNextRead(intake);
        assertSame(Intake.Setpoint.IN, intake.setpoint());
    }

    @Test
    public void theSensorSwitchesInToHoldOnceAPieceIsHeld() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = true;
        Intake intake = new Intake(io);
        intake.run(Intake.Setpoint.IN);
        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM * 3;
        step(intake);
        assertFalse(intake.hasPiece());
        assertSame(Intake.Setpoint.IN, intake.setpoint());
        assertFalse("IN is not done without a piece", intake.command(Intake.Setpoint.IN).isFinished());

        io.distanceCm = RobotConstants.Mechanisms.Intake.SENSOR_DISTANCE_CM / 2;
        untilTheNextRead(intake);
        assertTrue(intake.hasPiece());
        assertSame(Intake.Setpoint.HOLD, intake.setpoint());
        assertEquals(RobotConstants.Mechanisms.Intake.HOLD_POWER, io.power, EPS);
        assertTrue(intake.command(Intake.Setpoint.IN).isFinished());
        assertFalse("OUT is not done while a piece is held", intake.command(Intake.Setpoint.OUT).isFinished());

        io.distanceCm = Double.NaN; // no reading counts as no piece
        untilTheNextRead(intake);
        assertFalse(intake.hasPiece());
    }

    @Test
    public void withoutASensorThereIsNeverAPieceAndCommandsFinishAtOnce() {
        RobotConstants.Mechanisms.Intake.HAS_SENSOR = false;
        Intake intake = new Intake(io);
        io.distanceCm = 0.1; // ignored
        intake.command(Intake.Setpoint.IN).initialize();
        step(intake);
        assertFalse(intake.hasPiece());
        assertSame("IN keeps running", Intake.Setpoint.IN, intake.setpoint());
        assertTrue(intake.command(Intake.Setpoint.IN).isFinished());
        assertTrue(intake.command(Intake.Setpoint.OUT).isFinished());
    }

    @Test
    public void stopSendsZero() {
        Intake intake = new Intake(io);
        intake.run(Intake.Setpoint.IN);
        step(intake);
        assertTrue(io.power > 0);
        intake.stop();
        assertEquals(0, io.power, EPS);
        assertNull(intake.setpoint());
        step(intake);
        assertEquals(0, io.power, EPS);
    }
}
