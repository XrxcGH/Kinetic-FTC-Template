// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.FakeHardwareMap;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.hardware.HubReads;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * A hub that does not answer for a while, as the SDK shows it: every count and speed reads 0, and every switch false,
 * which is "pressed" for the lift. The first failed read takes a quarter second. Then the hub counts from 0 again (it
 * lost power), or goes on as before (only its cable was loose). No mechanism may drive into an end stop or say that it is
 * homed at a false place.
 */
public class SilentHubTest {
    private static final double DT = 0.02;
    private static final double FIRST_FAILED_READ_S = 0.25;
    private static final double BATTERY = 12;
    private static final double[] SILENT_S = {0.02, 0.3, 0.5, 1.0, 1.5, 4.0};
    /** When the hub goes silent, seconds after the move began: on the way, and at rest. */
    private static final double[] AFTER_S = {0.2, 0.35, 0.5, 0.8, 5};

    private final ExampleConstants constants = new ExampleConstants();
    private FakeHardwareMap hardware;
    private TestClock clock;
    private Rig rig;

    /** One motor on the hub, and what it moves (inches or degrees). */
    private final class Rig {
        final FakeHardwareMap.Motor motor;
        final FakeHardwareMap.Input bottomSwitch;
        final double ticksPerUnit;
        final double kv;
        final double gravity;
        final double bottom;
        final double top;
        double position;
        double speed;
        /** What the hub counts, with the motor's direction applied. */
        double count;
        boolean silent;
        boolean powerLost;
        /** Only the data cable is loose: the motor goes on with the power of the last command that arrived. */
        boolean keepsPower;
        double lastPower;
        /** The switch shows "pressed" wherever the mechanism is. */
        boolean switchFlickers;
        String hitStop;
        /** For how long (seconds) it has pushed on its top stop. */
        double pushedS;

        Rig(String motorName, String switchName, double ticksPerUnit, double kv, double gravity, double bottom, double top) {
            motor = hardware.motor(motorName);
            bottomSwitch = switchName == null ? null : hardware.input(switchName);
            this.ticksPerUnit = ticksPerUnit;
            this.kv = kv;
            this.gravity = gravity;
            this.bottom = bottom;
            this.top = top;
        }

        void step(double seconds) {
            if (!silent) lastPower = motor.power;
            for (double t = 0; t < seconds - DT / 2; t += DT) {
                double volts = silent && powerLost ? 0 : (silent && keepsPower ? lastPower : motor.power) * BATTERY;
                double push = volts - gravity;
                // without power the brake holds it, and it only sinks slowly
                double wanted = volts == 0 ? -Math.signum(gravity) * 0.3 / kv
                        : Math.abs(push) <= 0.1 ? 0 : (push - Math.signum(push) * 0.1) / kv;
                speed += (wanted - speed) * 0.3;
                double before = position;
                position = Math.max(bottom, Math.min(top, position + speed * DT));
                // after a silence of 250 ms it may roll into the stop, and its plan needs a moment to see that
                pushedS = position == top && push > 0.5 ? pushedS + DT : 0;
                if (pushedS > 0.1) hitStop = "the top stop with " + volts + " V";
                if (position == bottom && bottom < 0 && push < -0.5) hitStop = "the lower stop with " + volts + " V";
                if (position == bottom || position == top) speed = 0;
                count += (position - before) * ticksPerUnit;
            }
            show();
        }

        /** Gives the motor and the switch what the SDK would read now. */
        void show() {
            double sign = motor.direction == DcMotorSimple.Direction.REVERSE ? -1 : 1;
            motor.rawTicks = silent ? 0 : sign * count;
            motor.rawTicksPerS = silent ? 0 : sign * speed * ticksPerUnit;
            if (bottomSwitch != null) bottomSwitch.state = !silent && !switchFlickers && position > bottom;
        }
    }

    @Before
    public void setUp() {
        constants.install();
        clock = new TestClock().install();
        hardware = new FakeHardwareMap();
        hardware.battery(BATTERY);
        exampleMechanisms();
        forgetZeros();
    }

    /** The template's example numbers, whatever the team set. */
    private static void exampleMechanisms() {
        RobotConstants.Mechanisms.Lift.HAS_RIGHT_MOTOR = false;
        RobotConstants.Mechanisms.Lift.LIMIT_PRESSED_STATE = false;
        RobotConstants.Mechanisms.Lift.TICKS_PER_IN = 114.4;
        RobotConstants.Mechanisms.Lift.MIN_IN = 0;
        RobotConstants.Mechanisms.Lift.MAX_IN = 25;
        RobotConstants.Mechanisms.Lift.MAX_POWER = 0.8;
        RobotConstants.Mechanisms.Lift.HOME_VOLTS = 1.5;
        RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S = 10;
        RobotConstants.Mechanisms.Lift.KG = 0.6;
        RobotConstants.Mechanisms.Lift.KV = 0.3;
        RobotConstants.Mechanisms.Lift.KP = 0.8;
        RobotConstants.Mechanisms.Lift.TOLERANCE_IN = 0.5;
        RobotConstants.Mechanisms.Lift.MAX_VELOCITY = 25;
        RobotConstants.Mechanisms.Lift.MAX_ACCELERATION = 80;
        RobotConstants.Mechanisms.Lift.STOW_IN = 0.5;
        RobotConstants.Mechanisms.Lift.SCORE_IN = 22;
        RobotConstants.Mechanisms.Arm.LIMIT_PRESSED_STATE = false;
        RobotConstants.Mechanisms.Arm.TICKS_PER_DEG = 3.96;
        RobotConstants.Mechanisms.Arm.MIN_DEG = 0;
        RobotConstants.Mechanisms.Arm.MAX_DEG = 180;
        RobotConstants.Mechanisms.Arm.MAX_POWER = 0.7;
        RobotConstants.Mechanisms.Arm.HOME_VOLTS = 1.5;
        RobotConstants.Mechanisms.Arm.HOME_TIMEOUT_S = 10;
        RobotConstants.Mechanisms.Arm.KG = 0; // this arm weighs nothing
        RobotConstants.Mechanisms.Arm.KV = 0.02;
        RobotConstants.Mechanisms.Arm.KP = 0.04;
        RobotConstants.Mechanisms.Arm.TOLERANCE_DEG = 2;
        RobotConstants.Mechanisms.Arm.MAX_VELOCITY = 180;
        RobotConstants.Mechanisms.Arm.MAX_ACCELERATION = 360;
        RobotConstants.Mechanisms.Arm.STOW_DEG = 5;
        RobotConstants.Mechanisms.Arm.SCORE_DEG = 120;
        RobotConstants.Mechanisms.Turret.TICKS_PER_DEG = 3;
        RobotConstants.Mechanisms.Turret.MIN_DEG = -90;
        RobotConstants.Mechanisms.Turret.MAX_DEG = 90;
        RobotConstants.Mechanisms.Turret.MAX_POWER = 0.6;
        RobotConstants.Mechanisms.Turret.KV = 0.01;
        RobotConstants.Mechanisms.Turret.KP = 0.1;
        RobotConstants.Mechanisms.Turret.MAX_VELOCITY = 180;
        RobotConstants.Mechanisms.Turret.MAX_ACCELERATION = 480;
    }

    @After
    public void tearDown() {
        HubReads.close();
        forgetZeros();
        TestClock.uninstall();
        constants.restore();
    }

    private static void forgetZeros() {
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
    }

    /** One of the three mechanisms, so one test covers them all. */
    private interface Part {
        void update();

        void go(boolean score);

        boolean homed();

        double position();

        String problem();
    }

    private HubReads hub;

    private Part lift(boolean limitSwitch) {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = limitSwitch;
        rig = new Rig(RobotConstants.Hardware.LIFT_LEFT, limitSwitch ? RobotConstants.Hardware.LIFT_LIMIT : null,
                114.4, 0.3, 0.6, 0, 27);
        openHub();
        final Lift lift = new Lift(hardware.map);
        return new Part() {
            @Override
            public void update() {
                lift.update();
            }

            @Override
            public void go(boolean score) {
                lift.goTo(score ? Lift.Setpoint.SCORE : Lift.Setpoint.STOW);
            }

            @Override
            public boolean homed() {
                return lift.isHomed();
            }

            @Override
            public double position() {
                return lift.position();
            }

            @Override
            public String problem() {
                return lift.problem();
            }
        };
    }

    private Part arm(boolean limitSwitch) {
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = limitSwitch;
        rig = new Rig(RobotConstants.Hardware.ARM, limitSwitch ? RobotConstants.Hardware.ARM_LIMIT : null,
                3.96, 0.02, 0, 0, 190);
        openHub();
        final Arm arm = new Arm(hardware.map);
        return new Part() {
            @Override
            public void update() {
                arm.update();
            }

            @Override
            public void go(boolean score) {
                arm.goTo(score ? Arm.Setpoint.SCORE : Arm.Setpoint.STOW);
            }

            @Override
            public boolean homed() {
                return arm.isHomed();
            }

            @Override
            public double position() {
                return arm.position();
            }

            @Override
            public String problem() {
                return arm.problem();
            }
        };
    }

    private Part turret() {
        rig = new Rig(RobotConstants.Hardware.TURRET, null, 3, 0.01, 0, -100, 100);
        openHub();
        final Turret turret = new Turret(hardware.map);
        return new Part() {
            @Override
            public void update() {
                turret.update();
            }

            @Override
            public void go(boolean score) {
                turret.aim(score ? 80 : -10);
            }

            @Override
            public boolean homed() {
                return turret.problem() == null;
            }

            @Override
            public double position() {
                return turret.position();
            }

            @Override
            public String problem() {
                return turret.problem();
            }
        };
    }

    private void openHub() {
        rig.show();
        hub = new HubReads("Expansion Hub", FakeHardwareMap.HUB, new HubReads.Source() {
            @Override
            public boolean read() {
                return !rig.silent;
            }
        });
        HubReads.open(hub);
    }

    /** One loop of the robot; the first loop with a silent hub waits for the answer. */
    private void loop(Part part) {
        boolean waits = rig.silent && hub.answers();
        double seconds = waits ? FIRST_FAILED_READ_S : DT;
        clock.advance(seconds);
        if (waits) rig.step(seconds - DT);
        hub.read();
        part.update();
        rig.step(DT);
    }

    private void run(Part part, double seconds) {
        for (double t = 0; t < seconds; t += DT) loop(part);
    }

    /** Runs on, and fails when it hits a stop or says that it is homed at a false place. */
    private void watch(String name, Part part, double seconds, double tolerance) {
        for (double t = 0; t < seconds; t += DT) {
            double before = rig.position;
            loop(part);
            assertNull(name + ": it hit " + rig.hitStop, rig.hitStop);
            if (!hub.answers()) {
                assertEquals(name + ": no power without a reading", 0, rig.motor.power, 0);
            } else if (part.homed() && rig.motor.power != 0 && !Double.isNaN(part.position())) {
                assertEquals(name + ": homed at a false place", before, part.position(), tolerance);
            }
        }
    }

    private Part build(int which) {
        forgetZeros();
        if (which < 2) return lift(which == 0);
        if (which < 4) return arm(which == 2);
        return turret();
    }

    private static final String[] NAMES = {"lift with a switch", "lift", "arm with a switch", "arm", "turret"};

    /** Every mechanism, every outage, on the way up and down and at rest, and then sent up or down. */
    private void everyOutage(boolean powerLost) {
        for (int which = 0; which < NAMES.length; which++) {
            double unit = which < 2 ? 1 : 5;
            for (double silent : SILENT_S) {
                for (double after : AFTER_S) {
                    for (int moves = 0; moves < 4; moves++) {
                        boolean up = moves < 2;
                        boolean thenScore = moves % 2 == 0;
                        String name = NAMES[which] + ", " + (up ? "up" : "down") + " for " + after + " s, silent for "
                                + silent + " s, then " + (thenScore ? "SCORE" : "STOW");
                        Part part = build(which);
                        run(part, 1);
                        assertTrue(name, part.homed());
                        if (!up) {
                            part.go(true);
                            run(part, 5);
                        }
                        part.go(up);
                        run(part, after);

                        rig.silent = true;
                        rig.powerLost = powerLost;
                        rig.show();
                        watch(name, part, silent, unit);
                        rig.silent = false;
                        if (powerLost) {
                            rig.count = 0;
                            rig.motor.power = 0;
                        }
                        rig.show();
                        part.go(thenScore);
                        watch(name, part, 25, unit);
                        if (which < 4) {
                            assertNull(name, part.problem());
                            double goal = which < 2 ? (thenScore ? 22 : 0.5) : thenScore ? 120 : 5;
                            assertEquals(name + ": it goes on", goal, rig.position, unit);
                        } else if (part.problem() != null) {
                            assertTrue(name, part.problem().contains("face forward"));
                            assertEquals(name, 0, rig.motor.power, 0);
                        } else {
                            assertEquals(name + ": it goes on", thenScore ? 80 : -10, rig.position, unit);
                        }
                    }
                }
            }
        }
    }

    @Test
    public void aHubThatLostPowerNeverCausesAWrongPlace() {
        everyOutage(true);
    }

    @Test
    public void aHubWithALooseCableNeverCausesAWrongPlace() {
        everyOutage(false);
    }

    /** One failed read far from 0, or a few, while it moves: the hub kept its counts, so the move goes on. */
    @Test
    public void aGlitchDuringAMoveCostsNothing() {
        for (int which = 0; which < NAMES.length; which++) {
            for (int loops = 0; loops <= 4; loops++) { // 0: one that takes the 250 ms of the SDK
                for (int after = 3; after <= 60; after += 3) {
                    for (int up = 0; up < 2; up++) {
                        String name = NAMES[which] + (up == 1 ? " up" : " down") + ", " + loops + " lost after " + after;
                        Part part = build(which);
                        run(part, 1);
                        part.go(up == 0);
                        run(part, 5);
                        part.go(up == 1);
                        run(part, after * DT);
                        double last = rig.position;
                        if (loops > 0) glitch(part, loops, false);
                        else lostRead(part);
                        // close to 0 a hub that started again shows the same count, so there it homes again to be sure
                        if (loops == 0 && Math.abs(rig.position) < (which < 2 ? 3 : which < 4 ? 33 : 18)) continue;
                        for (int i = 0; i < 250; i++) {
                            loop(part);
                            assertTrue(name + ": homed", part.homed());
                            double back = up == 1 ? last - rig.position : rig.position - last;
                            assertTrue(name + ": it went back " + back, back < (which < 2 ? 0.6 : 5));
                            last = rig.position;
                        }
                        assertNull(name, part.problem());
                        double goal = which < 2 ? (up == 1 ? 22 : 0.5) : which < 4 ? (up == 1 ? 120 : 5) : up == 1 ? 80 : -10;
                        assertEquals(name, goal, rig.position, which < 2 ? 0.6 : 3);
                    }
                }
            }
        }
    }

    /** The same, but the hub started again meanwhile and counts from 0: the zero may be wrong by a little at most. */
    @Test
    public void aGlitchThatLosesTheCountsNeverCausesAWrongPlace() {
        for (int which = 0; which < NAMES.length; which++) {
            for (int loops = 1; loops <= 4; loops++) {
                for (int after = 3; after <= 60; after += 3) {
                    for (int up = 0; up < 2; up++) {
                        String name = NAMES[which] + (up == 1 ? " up" : " down") + ", " + loops + " lost after " + after;
                        Part part = build(which);
                        run(part, 1);
                        part.go(up == 0);
                        run(part, 5);
                        part.go(up == 1);
                        run(part, after * DT);
                        glitch(part, loops, true);
                        watch(name, part, 10, which < 2 ? 0.7 + 0.4 * loops : 6 + 3.5 * loops);
                    }
                }
            }
        }
    }

    /** One failed read of a hub that answered until now: the SDK waits 250 ms for it. */
    private void lostRead(Part part) {
        rig.silent = true;
        rig.show();
        loop(part);
        rig.silent = false;
        rig.show();
    }

    /** {@code loops} failed reads in a row, each in a loop of the usual length. */
    private void glitch(Part part, int loops, boolean countsLost) {
        rig.silent = true;
        rig.powerLost = countsLost;
        rig.show();
        for (int i = 0; i < loops; i++) {
            clock.advance(DT);
            hub.read();
            part.update();
            rig.step(DT);
        }
        rig.silent = false;
        if (countsLost) rig.count = 0;
        rig.show();
    }

    /** The lift stood still and the hub kept its count: nothing was lost, so it must not go down first. */
    @Test
    public void aLiftAtRestKeepsItsZeroWhenTheCountIsTheSame() {
        Part lift = build(1);
        run(lift, 1);
        lift.go(true);
        run(lift, 5);
        rig.silent = true;
        rig.show();
        run(lift, 0.1);
        rig.silent = false;
        rig.show();
        double lowest = rig.position;
        for (int i = 0; i < 100; i++) {
            loop(lift);
            lowest = Math.min(lowest, rig.position);
        }
        assertTrue("it stayed up, lowest " + lowest, lowest > 20);
        assertTrue(lift.homed());
    }

    /** A loose data cable: the hub keeps its counts and the motor its power, so nothing needs to move afterward. */
    @Test
    public void aRaisedMechanismStaysUpWhenOnlyTheDataCableWasLoose() {
        for (int which = 0; which < 4; which++) {
            for (double silent : new double[]{0.02, 0.3, 0.33, 0.5, 0.7, 1, 2}) {
                String name = NAMES[which] + ", silent for " + silent + " s";
                Part part = build(which);
                run(part, 1);
                part.go(true);
                run(part, 5);
                double at = rig.position;
                rig.silent = true;
                rig.keepsPower = true;
                rig.show();
                run(part, silent);
                rig.silent = false;
                rig.show();
                for (int i = 0; i < 250; i++) {
                    loop(part);
                    assertEquals(name, at, rig.position, which < 2 ? 0.5 : 3);
                    assertTrue(name, part.homed());
                    assertNull(name, part.problem());
                }
            }
        }
    }

    /** Homing without a switch ends when the mechanism stands still. A silent hub also reads "stands still". */
    @Test
    public void aHubThatGoesSilentDuringHomingDoesNotEndIt() {
        for (int n = 0; n < 4 * SILENT_S.length; n++) {
            double silent = SILENT_S[n / 4];
            boolean isLift = n % 4 < 2;
            hardware = new FakeHardwareMap();
            hardware.battery(BATTERY);
            forgetZeros();
            RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = false;
            // these stop when the hub loses power, so their first good read says that they stand still
            rig = isLift ? new Rig(RobotConstants.Hardware.LIFT_LEFT, null, 114.4, 0.3, 0, 0, 27)
                    : new Rig(RobotConstants.Hardware.ARM, null, 3.96, 0.02, 0, 0, 190);
            rig.powerLost = n % 2 == 0;
            rig.position = isLift ? 15 : 100;
            openHub();
            Lift lift = isLift ? new Lift(hardware.map) : null;
            Arm arm = isLift ? null : new Arm(hardware.map);
            for (int i = 0; i < 2000; i++) {
                clock.advance(DT);
                rig.silent = i >= 20 && i < 20 + silent / DT;
                rig.show();
                hub.read();
                if (isLift) lift.update();
                else arm.update();
                if (isLift ? lift.isHomed() : arm.isHomed()) assertEquals("silent for " + silent, 0, rig.position, 0.1);
                rig.step(DT);
            }
            assertTrue(isLift ? lift.isHomed() : arm.isHomed());
        }
    }

    /** A loose wire that shows "pressed" just before and just after a silence was not pressed all the time in between. */
    @Test
    public void aSwitchThatFlickersAroundASilenceIsNotTheBottom() {
        for (int which = 0; which <= 2; which += 2) {
            Part part = build(which);
            run(part, 1);
            part.go(true);
            run(part, 5);
            double at = part.position();
            rig.switchFlickers = true;
            rig.show();
            loop(part);
            rig.silent = true;
            rig.keepsPower = true;
            rig.show();
            run(part, 0.5);
            rig.silent = false;
            rig.show();
            loop(part);
            rig.switchFlickers = false;
            rig.show();
            run(part, 1);
            assertEquals(NAMES[which], at, part.position(), which == 0 ? 0.5 : 3);
            assertTrue(part.homed());
        }
    }

    /**
     * TeleOp starts with a raised mechanism and a silent hub, and an error stops everything before the first reading: its
     * place is not known, so nothing may drive it to 0 when the hub answers with the old count. A turret that is built
     * now stays off, so it has its own test.
     */
    @Test
    public void holdStillBeforeTheFirstReadingMovesNothing() {
        for (int which = 0; which < 4; which++) {
            Part auto = build(which);
            run(auto, 1);
            auto.go(true);
            run(auto, 5);
            assertTrue(NAMES[which] + " is up", rig.position > 20);
            rig.silent = true;
            rig.show();
            hub.read();
            Lift lift = which < 2 ? new Lift(hardware.map) : null;
            Arm arm = which < 2 ? null : new Arm(hardware.map);
            for (int i = 0; i < 100; i++) {
                if (i == 3) {
                    if (lift != null) lift.holdStill();
                    else arm.holdStill();
                }
                rig.silent = i < 5; // less than 0.1 seconds, and the count is the old one: zero is still right
                rig.show();
                clock.advance(DT);
                hub.read();
                if (lift != null) lift.update();
                else arm.update();
                assertEquals(NAMES[which] + ", loop " + i, 0, rig.motor.power, 0);
                rig.step(DT);
            }
        }
    }

    /** The same with a turret that was built while the hub still answered, and the way that the auto calls it. */
    @Test
    public void holdStillBeforeTheFirstReadingLeavesATurnedTurretAlone() {
        Part auto = build(4);
        run(auto, 1);
        auto.go(true);
        run(auto, 5);
        assertTrue("it is turned", rig.position > 20);
        Turret turret = new Turret(hardware.map);
        assertNull(turret.problem());
        Superstructure superstructure = new Superstructure(null, null, null, turret, null, null);
        for (int i = 0; i < 100; i++) {
            if (i == 3) superstructure.holdStill();
            rig.silent = i < 5;
            rig.show();
            clock.advance(DT);
            hub.read();
            turret.update();
            assertEquals("loop " + i, 0, rig.motor.power, 0);
            rig.step(DT);
        }
        assertNull(turret.problem());
    }

    @Test
    public void theDriverStationIsTold() {
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        rig = new Rig(RobotConstants.Hardware.LIFT_LEFT, RobotConstants.Hardware.LIFT_LIMIT, 114.4, 0.3, 0.6, 0, 27);
        openHub();
        final Lift lift = new Lift(hardware.map);
        Part part = new Part() {
            @Override
            public void update() {
                lift.update();
            }

            @Override
            public void go(boolean score) {
            }

            @Override
            public boolean homed() {
                return lift.isHomed();
            }

            @Override
            public double position() {
                return lift.position();
            }

            @Override
            public String problem() {
                return lift.problem();
            }
        };
        run(part, 1);
        lift.goTo(Lift.Setpoint.SCORE);
        run(part, 5);
        assertNull(lift.notice());
        rig.silent = true;
        rig.powerLost = true;
        rig.show();
        run(part, 0.5);
        assertFalse(lift.atTarget());
        rig.silent = false;
        rig.count = 0;
        rig.show();
        loop(part);
        assertFalse(lift.isHomed());
        assertEquals("no homing in the loop that lost the zero", 0, rig.motor.power, 0);
        loop(part);
        assertTrue("then it homes", rig.motor.power < 0);
        assertEquals("its height is not known any more, so it homes again. It moves down slowly, and then it can go "
                + "back up by itself: keep hands away", lift.notice());
        lift.holdStill();
        run(part, 0.2);
        assertEquals(0, rig.motor.power, 0);
        assertTrue(lift.notice(), lift.notice().contains("no power"));
        lift.rehome();
        run(part, 20);
        assertTrue(lift.isHomed());
        assertNull(lift.notice());
    }

    /** INIT with a silent hub: the turret must not take the made-up 0 as facing forward. */
    @Test
    public void aTurretDoesNotTakeItsZeroFromASilentHub() {
        rig = new Rig(RobotConstants.Hardware.TURRET, null, 3, 0.01, 0, -100, 100);
        rig.silent = true;
        openHub();
        Turret turret = new Turret(hardware.map);
        assertNotNull(turret.problem());
        assertTrue(turret.problem(), turret.problem().contains("hub does not answer"));
        rig.silent = false;
        rig.count = 60;
        rig.show();
        hub.read();
        turret.aim(80);
        turret.update();
        assertEquals(0, rig.motor.power, 0);
        turret = new Turret(hardware.map); // INIT again
        assertNull(turret.problem());
        assertEquals(0, turret.readAngle(), 0.1);
    }

    @Test
    public void aFlywheelGetsNoPowerAndThenSpinsAgain() {
        for (int loops : new int[]{1, 15, 25, 50, 100}) flywheelWithASilentHub(loops);
    }

    /** The time without a reading does not count as time in which the wheel did not turn. */
    @Test
    public void aSilenceIsNotAWheelThatStandsStill() {
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = false;
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.FLYWHEEL);
        final boolean[] silent = {false};
        hub = new HubReads("Expansion Hub", FakeHardwareMap.HUB, new HubReads.Source() {
            @Override
            public boolean read() {
                return !silent[0];
            }
        });
        HubReads.open(hub);
        Flywheel flywheel = new Flywheel(hardware.map);
        flywheel.spinRpm(3000);
        for (int i = 0; i < 135; i++) { // the wheel is heavy: it does not turn yet, before and after the silence
            silent[0] = i >= 15 && i < 115;
            clock.advance(DT);
            hub.read();
            flywheel.update();
            assertNull("loop " + i, flywheel.problem());
        }
        assertTrue(motor.power > 0);
    }

    private void flywheelWithASilentHub(int loops) {
        RobotConstants.Mechanisms.Flywheel.HAS_FOLLOWER = false;
        FakeHardwareMap.Motor motor = hardware.motor(RobotConstants.Hardware.FLYWHEEL);
        final boolean[] silent = {false};
        hub = new HubReads("Expansion Hub", FakeHardwareMap.HUB, new HubReads.Source() {
            @Override
            public boolean read() {
                return !silent[0];
            }
        });
        HubReads.open(hub);
        Flywheel flywheel = new Flywheel(hardware.map);
        flywheel.spinRpm(3000);
        for (int i = 0; i < 60 + loops; i++) {
            silent[0] = i >= 40 && i < 40 + loops;
            clock.advance(DT);
            motor.rawTicks = silent[0] ? 0 : 1000 + 20 * i;
            motor.rawTicksPerS = silent[0] ? 0 : 1000;
            hub.read();
            flywheel.update();
            assertEquals("loop " + i, silent[0], motor.power == 0);
            assertNull(flywheel.problem());
        }
    }
}