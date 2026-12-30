// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

/**
 * Many made-up lifts, arms, and turrets: healthy ones that must never be switched off, lose their zero, or stay short of
 * their goal, and broken ones that must not be driven into their end stops. Every robot is different: its loops take 5 to
 * 250 ms, its motor is up to 25% faster or slower than kV says, and it has friction, a load, a small kI, or somebody who
 * holds or pushes it. The random numbers start from fixed seeds, so every run is the same.
 */
public class RandomMechanismsTest {
    private static final int LIFT = 0;
    private static final int ARM = 1;
    private static final int TURRET = 2;
    private static final String[] NAMES = {"lift", "arm", "turret"};
    private static final double[] KV = {0.3, 0.02, 0.02};
    private static final double[] KG = {0.6, 0.9, 0};
    private static final double[] KP = {0.8, 0.04, 0.1};
    private static final double[] LOWEST = {0, 0, -100};
    private static final double[] HIGHEST = {25.5, 185, 100};
    /** The shortest and the longest loop of a robot (seconds); every loop is a random time between them. */
    private static final double[][] LOOPS = {{0.005, 0.005}, {0.02, 0.02}, {0.05, 0.05}, {0.1, 0.1}, {0.02, 0.1}, {0.25, 0.25},
            {0.005, 0.25}};
    /** The first five of these: no loop is longer than 100 ms. */
    private static final int NORMAL_LOOPS = 5;
    private static final int ROBOTS = 12;
    private static final double BATTERY = 12.5;

    private final ExampleConstants constants = new ExampleConstants();
    private TestClock clock;

    /** What the mechanism really does, whether or not its encoder reports it. */
    private static final class Plant implements Lift.LiftIO, Arm.ArmIO, Turret.TurretIO {
        final int kind;
        final double ticksPerUnit;
        double kv;
        double weight;
        double friction;
        /** It needs this many times as much push to start as to go on. */
        double sticks = 1;
        double position;
        double speed;
        double volts;
        /** The push of a hand or another robot (volts). */
        double pushed;
        double zeroAt;
        double deadCount = Double.NaN;
        boolean held;
        /** Its hub does not answer, and its motor has no power meanwhile. */
        boolean silent;
        /** How long the motor pushed against an end stop, harder than its weight (seconds). */
        double onStop;

        Plant(int kind, double ticksPerUnit) {
            this.kind = kind;
            this.ticksPerUnit = ticksPerUnit;
            kv = KV[kind];
            weight = KG[kind];
        }

        private double weightVolts() {
            return kind == ARM ? weight * Math.cos(Math.toRadians(position - 30)) : weight;
        }

        void step(double seconds) {
            int steps = (int) Math.max(1, Math.round(seconds / 0.0025));
            for (int i = 0; i < steps; i++) {
                double dt = seconds / steps;
                double push = volts - weightVolts() + pushed;
                double limit = speed == 0 ? friction * sticks : friction;
                double goes = Math.abs(push) <= limit ? 0 : (push - Math.signum(push) * friction) / kv;
                speed += (goes - speed) * dt / 0.06; // a motor needs a moment
                if (held || goes == 0 && Math.abs(speed) < 1e-4 * HIGHEST[kind]) speed = 0;
                position += speed * dt;
                if (position <= LOWEST[kind] || position >= HIGHEST[kind]) {
                    double side = position <= LOWEST[kind] ? -1 : 1;
                    position = side < 0 ? LOWEST[kind] : HIGHEST[kind];
                    if (speed * side > 0) speed = 0;
                    double holds = side < 0 ? 0 : KG[kind];
                    if (volts * side > holds + 0.3) onStop += dt;
                }
            }
        }

        @Override
        public double positionTicks() {
            if (silent) return Double.NaN;
            return Double.isNaN(deadCount) ? Math.floor((position - zeroAt) * ticksPerUnit) : deadCount;
        }

        @Override
        public double velocityTicksPerSec() {
            if (silent) return Double.NaN;
            return Double.isNaN(deadCount) ? speed * ticksPerUnit : 0;
        }

        @Override
        public boolean limitPressed() {
            return position <= (kind == ARM ? 0.2 : 0.02);
        }

        @Override
        public double batteryVolts() {
            return BATTERY;
        }

        @Override
        public void setPower(double power) {
            volts = power * BATTERY;
        }

        @Override
        public void updateInputs(Arm.ArmInputs inputs) {
            inputs.positionTicks = positionTicks();
            inputs.velocityTicks = velocityTicksPerSec();
            inputs.batteryVolts = BATTERY;
            inputs.limitPressed = limitPressed();
        }

        @Override
        public void setVolts(double v) {
            volts = v;
        }
    }

    /** One robot with one of the three mechanisms. */
    private final class Robot {
        final int kind;
        final Random random;
        final double[] loop;
        final Plant real;
        final String name;
        Lift lift;
        Arm arm;
        Turret turret;

        Robot(int kind, int loops, int number, String what) {
            this.kind = kind;
            loop = LOOPS[loops];
            random = new Random(((kind * 100 + loops) * 1000L + number + what.hashCode() * 1000003L) * 0x9E3779B97F4A7C15L);
            random.nextInt();
            name = NAMES[kind] + " " + number + ", " + what + ", loops of " + loop[0] + " to " + loop[1] + " s";
            Lift.forgetZero();
            Arm.forgetZero();
            Turret.forgetZero();
            real = new Plant(kind, kind == LIFT ? RobotConstants.Mechanisms.Lift.TICKS_PER_IN
                    : kind == ARM ? RobotConstants.Mechanisms.Arm.TICKS_PER_DEG : RobotConstants.Mechanisms.Turret.TICKS_PER_DEG);
            real.kv *= between(0.75, 1.25);
            real.sticks = between(1, 1.3);
            real.friction = between(0.1, 0.7) * KP[kind] * tolerance();
        }

        double between(double low, double high) {
            return low + random.nextDouble() * (high - low);
        }

        double tolerance() {
            return kind == LIFT ? RobotConstants.Mechanisms.Lift.TOLERANCE_IN
                    : kind == ARM ? RobotConstants.Mechanisms.Arm.TOLERANCE_DEG : RobotConstants.Mechanisms.Turret.TOLERANCE_DEG;
        }

        /** Builds it, and homes it. */
        void start() {
            if (kind == LIFT) lift = new Lift(real);
            else if (kind == ARM) arm = new Arm(real);
            else turret = new Turret(real);
            for (int i = 0; i < 5000 && !homed(); i++) loop();
            assertTrue(name + " homes", homed());
        }

        void loop() {
            double dt = between(loop[0], loop[1]);
            if (lift != null) lift.update();
            else if (arm != null) arm.update();
            else turret.update();
            real.step(dt);
            clock.advance(dt);
        }

        void run(double seconds) {
            for (double end = clock.nowS() + seconds; clock.nowS() < end; ) loop();
        }

        void goTo(double goal) {
            if (lift != null) lift.goTo(goal);
            else if (arm != null) arm.goTo(goal);
            else turret.aim(goal);
        }

        double anyGoal() {
            return kind == LIFT ? between(0.5, 24) : kind == ARM ? between(5, 170) : between(-85, 85);
        }

        boolean homed() {
            return lift != null ? lift.isHomed() : arm != null ? arm.isHomed() : turret.problem() == null;
        }

        String problem() {
            return lift != null ? lift.problem() : arm != null ? arm.problem() : turret.problem();
        }

        String notice() {
            return lift != null ? lift.notice() : arm != null ? arm.notice() : turret.notice();
        }

        double reads() {
            return lift != null ? lift.position() : arm != null ? arm.position() : turret.position();
        }
    }

    @Before
    public void setUp() {
        constants.install();
        clock = new TestClock().install();
        RobotConstants.Mechanisms.Lift.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Lift.HOME_TIMEOUT_S = 20;
        RobotConstants.Mechanisms.Arm.HAS_LIMIT_SWITCH = true;
        RobotConstants.Mechanisms.Arm.HOME_TIMEOUT_S = 20;
        RobotConstants.Mechanisms.Turret.KV = KV[TURRET];
    }

    @After
    public void tearDown() {
        Lift.forgetZero();
        Arm.forgetZero();
        Turret.forgetZero();
        TestClock.uninstall();
        constants.restore();
    }

    /** What happens to a healthy robot in the middle of a move. */
    private enum Trouble {
        NONE, HELD, PUSHED, LOADED, SMALL_KI
    }

    private void healthy(Trouble trouble, int loops) {
        for (int kind = LIFT; kind <= TURRET; kind++) {
            for (int number = 0; number < ROBOTS; number++) {
                Robot robot = new Robot(kind, loops, number, trouble.toString());
                Plant real = robot.real;
                double ki = trouble == Trouble.SMALL_KI ? robot.between(0.1, 0.5) * KP[kind] : 0;
                RobotConstants.Mechanisms.Lift.KI = kind == LIFT ? ki : 0;
                RobotConstants.Mechanisms.Arm.KI = kind == ARM ? ki : 0;
                RobotConstants.Mechanisms.Turret.KI = kind == TURRET ? ki : 0;
                if (ki > 0) real.friction = robot.between(1, 1.5) * KP[kind] * robot.tolerance(); // only kI gets it there
                robot.start();
                for (int move = 0; move < 4; move++) {
                    double goal = robot.anyGoal();
                    robot.goTo(goal);
                    if (trouble == Trouble.LOADED) real.weight = KG[kind] * robot.between(0.8, 1.2);
                    robot.run(robot.between(0, 1.2));
                    real.held = trouble == Trouble.HELD;
                    if (trouble == Trouble.PUSHED) real.pushed = robot.between(-2, 2);
                    if (real.held || real.pushed != 0) robot.run(robot.between(0.1, 2));
                    real.held = false;
                    real.pushed = 0;
                    robot.run(trouble == Trouble.SMALL_KI ? 25 : 8);
                    // the gains let it hang this far below its goal
                    double error = Math.max(robot.tolerance(), (real.friction * real.sticks
                            + Math.abs(real.weight - KG[kind])) / KP[kind]) * 1.05 + 2 / real.ticksPerUnit;
                    // an arm near its highest point waits for the driver
                    for (int press = 0; press < 3 && Math.abs(real.position - goal) > error; press++) {
                        // and with loops of 0.25 s one loop is a sixth of the travel, so it may be too close to its end stop
                        assertTrue(robot.name + " at " + real.position + " says that it did not reach " + goal,
                                kind == ARM || LOOPS[loops][1] >= 0.25);
                        // it still moves
                        for (int i = 0; i < 2000 && press == 0 && robot.notice() == null; i++) robot.run(LOOPS[loops][0]);
                        assertTrue(robot.name, press > 0 || robot.notice() != null);
                        robot.goTo(goal);
                        robot.run(5);
                    }
                    if (LOOPS[loops][1] >= 0.25 && Math.abs(real.position - goal) > error) break;
                    assertNull(robot.name + " to " + goal, robot.problem());
                    assertTrue(robot.name + " keeps its zero", robot.homed());
                    assertEquals(robot.name, goal, real.position, error);
                }
            }
        }
    }

    @Test
    public void healthyMechanismsReachTheirGoalsWithAnyLoopTime() {
        for (int loops = 0; loops < LOOPS.length; loops++) {
            healthy(Trouble.NONE, loops);
            healthy(Trouble.LOADED, loops);
        }
    }

    @Test
    public void aMechanismThatWasHeldGoesOnByItself() {
        for (int loops = 0; loops < LOOPS.length; loops++) healthy(Trouble.HELD, loops);
    }

    /** Pushed fast in a very slow loop, it can look like a hub that started again, so this looks at loops up to 100 ms. */
    @Test
    public void aMechanismThatWasPushedGoesBack() {
        for (int loops = 0; loops < NORMAL_LOOPS; loops++) healthy(Trouble.PUSHED, loops);
    }

    @Test
    public void aSmallKiGetsTheTimeItNeeds() {
        for (int loops = 0; loops < NORMAL_LOOPS; loops++) healthy(Trouble.SMALL_KI, loops);
    }

    /** The encoder dies in the middle of a move, or before one; then the driver presses the button again and again. */
    @Test
    public void aDeadEncoderDoesNotDriveAMechanismIntoItsEndStop() {
        for (int loops = 0; loops < NORMAL_LOOPS; loops++) {
            for (int kind = LIFT; kind <= TURRET; kind++) {
                for (int number = 0; number < 3 * ROBOTS; number++) {
                    boolean atRest = number % 3 != 0;
                    Robot robot = new Robot(kind, loops, number, atRest ? "dead at rest" : "dies on the way");
                    robot.start();
                    robot.goTo(robot.anyGoal());
                    robot.run(6);
                    double goal = robot.anyGoal();
                    if (!atRest) {
                        robot.goTo(goal);
                        robot.run(robot.between(0, 1));
                    }
                    robot.real.deadCount = robot.real.positionTicks();
                    robot.real.onStop = 0;
                    robot.goTo(goal);
                    boolean said = false; // an arm that sank to its switch starts again from there
                    for (int i = 0; i < 6; i++) {
                        robot.run(2);
                        said |= robot.problem() != null || robot.notice() != null
                                || Math.abs(robot.reads() - goal) <= robot.tolerance();
                        if (number % 3 == 2) robot.goTo(goal);
                    }
                    assertEquals(robot.name + " to " + goal + " pushes on its end stop", 0, robot.real.onStop, 0.2);
                    assertTrue(robot.name + " says so", said);
                }
            }
        }
    }

    /** A cable that is off still picks up a false count now and then. That must not start the tries again and again. */
    @Test
    public void falseCountsDoNotGiveADeadEncoderEndlessTries() {
        for (double every : new double[]{0.1, 0.5, 1}) {
            for (int number = 0; number < ROBOTS; number++) {
                Robot robot = new Robot(LIFT, 1, number, "a false count every " + every + " s");
                robot.start();
                robot.goTo(robot.between(3, 15));
                robot.run(6);
                double count = robot.real.positionTicks();
                robot.real.deadCount = count;
                robot.goTo(24);
                for (int i = 0; i < 60 / every; i++) {
                    robot.real.deadCount = count + 3 * (i % 2);
                    if (i % (int) (4 / every) == 0) robot.goTo(24); // the driver presses the button again and again
                    robot.run(every);
                }
                assertEquals(robot.name + " pushes on its end stop", 0, robot.real.onStop, 0.2);
                assertNotNull(robot.name + " says so", robot.problem() == null ? robot.notice() : robot.problem());
            }
        }
    }

    /**
     * With much friction, a push that only overcomes friction is not a way that the arm went. Most arms go back over their
     * highest point without a second press; the others wait there for the driver.
     */
    @Test
    public void anArmWithMuchFrictionRarelyWaitsForASecondPress() {
        int waits = 0;
        for (int number = 0; number < 10 * ROBOTS; number++) {
            Robot robot = new Robot(ARM, 1, number, "friction");
            robot.real.friction = robot.between(0.4, 0.6);
            RobotConstants.Mechanisms.Arm.KS = robot.real.friction;
            robot.start();
            robot.goTo(robot.between(110, 170));
            robot.run(8);
            if (robot.notice() != null) robot.goTo(140);
            robot.run(8);
            double goal = robot.between(5, 60);
            robot.goTo(goal);
            robot.run(12);
            assertNull(robot.name + " to " + goal, robot.problem());
            if (Math.abs(robot.real.position - goal) > 15) {
                waits++;
                assertNotNull(robot.name + " says so", robot.notice());
            }
        }
        assertEquals("arms that wait for a second press", 0, waits, 0);
    }

    /** Its encoder dies on the way to a goal close to the end stop. It may roll into the stop, but it hardly pushes there. */
    @Test
    public void anEncoderThatDiesCloseToTheEndDoesNotPushOnTheStop() {
        for (int kind = LIFT; kind <= TURRET; kind += 2) {
            for (int loops = 1; loops <= 3; loops += 2) {
                for (int number = 0; number < 122; number++) {
                    Robot robot = new Robot(kind, loops, number, "dies close to the end");
                    robot.real.kv = KV[kind];
                    robot.start();
                    double from = kind == LIFT ? 0.5 : -88, goal = kind == LIFT ? 24.5 : 88;
                    robot.goTo(from);
                    robot.run(5);
                    robot.goTo(goal);
                    double at = from + (goal - from) * (number + 1) / 124;
                    for (int i = 0; i < 2000 && robot.real.position < at; i++) robot.loop();
                    robot.real.deadCount = robot.real.positionTicks();
                    for (int press = 0; press < 5; press++) {
                        robot.run(4);
                        robot.goTo(goal);
                    }
                    assertEquals(robot.name + ", died at " + at + ", pushes on its end stop", 0, robot.real.onStop, 0.15);
                }
            }
        }
    }
    /** A driver taps the button three times while something holds it for a second. Then it goes on. */
    @Test
    public void threeQuickPressesDoNotSwitchAHeldMechanismOff() {
        for (int kind = LIFT; kind <= TURRET; kind++) {
            for (int number = 0; number < 3 * ROBOTS; number++) {
                Robot robot = new Robot(kind, 1, number, "three quick presses");
                robot.start();
                robot.goTo(kind == LIFT ? 5 : kind == ARM ? 20 : -50);
                robot.run(5);
                double goal = kind == LIFT ? 22 : kind == ARM ? 70 : 50;
                robot.goTo(goal);
                robot.run(0.1);
                robot.real.held = true;
                for (int press = 0; press < 3; press++) {
                    robot.run(0.3);
                    robot.goTo(goal);
                }
                robot.run(0.3);
                robot.real.held = false;
                robot.run(10);
                assertNull(robot.name, robot.problem());
            }
        }
    }

    /** The hub gives no reading for half a second just after a move far from 0 begins. In that time no push moved anything. */
    @Test
    public void aLostReadingOwesNothing() {
        for (int kind = LIFT; kind <= TURRET; kind++) {
            for (int number = 0; number < ROBOTS; number++) {
                Robot robot = new Robot(kind, 1, number, "a short silence");
                robot.start();
                robot.goTo(kind == LIFT ? 5 : kind == ARM ? 60 : -50);
                robot.run(5);
                robot.real.held = true; // it did not start yet
                robot.goTo(kind == LIFT ? 22 : kind == ARM ? 100 : 50);
                robot.run(0.05);
                robot.real.silent = true;
                for (int i = 0; i < 25; i++) robot.loop();
                robot.real.silent = robot.real.held = false;
                for (int i = 0; i < 25; i++) {
                    robot.loop();
                    assertNull(robot.name + " in loop " + i, robot.notice());
                }
            }
        }
    }

    /** A second press of the same button starts the next try at once, not when the clock says so. */
    @Test
    public void everyButtonTriesAgainAtOnce() {
        for (int kind = LIFT; kind <= TURRET; kind++) {
            for (int named = 0; named < 2; named++) {
                Robot robot = new Robot(kind, 1, named, "pressed again");
                robot.real.friction = 0.02;
                robot.start();
                robot.goTo(kind == LIFT ? 5 : kind == ARM ? 10 : -30);
                robot.run(5);
                robot.real.held = true;
                press(robot, named == 1);
                robot.run(2.4); // the tries after 0.5 and 1.5 s are over, and the clock waits 2 s for the last one
                double holds = robot.real.volts;
                press(robot, named == 1);
                robot.run(0.05);
                assertTrue(robot.name + " " + named + " pushes: " + robot.real.volts + " V", robot.real.volts > holds + 0.5);
            }
        }
    }

    private void press(Robot robot, boolean named) {
        if (!named) robot.goTo(robot.kind == LIFT ? 22 : robot.kind == ARM ? 60 : 30);
        else if (robot.lift != null) robot.lift.goTo(Lift.Setpoint.SCORE);
        else if (robot.arm != null) robot.arm.goTo(Arm.Setpoint.SCORE);
        else robot.turret.aim(Turret.Setpoint.FORWARD);
    }

    /** The first move after INIT is small, so the push is too, and friction holds the turret. It is not switched off. */
    @Test
    public void aSmallFirstMoveDoesNotSwitchATurretOff() {
        for (double goal = 2; goal <= 12; goal++) {
            Robot robot = new Robot(TURRET, 1, (int) goal, "a small first move");
            robot.real.friction = 1.5;
            robot.start();
            robot.goTo(goal);
            robot.run(15);
            assertNull(robot.name, robot.problem());
            robot.goTo(60);
            robot.run(10);
            assertNull(robot.name, robot.problem());
            assertEquals(robot.name, 60, robot.real.position, 1.5 * 1.3 / KP[TURRET] * 1.05);
        }
    }

    /** Something blocks the way up until every try failed. The button for the way back must still work. */
    @Test
    public void theOtherDirectionWorksAfterThreeFailedTries() {
        for (int kind = LIFT; kind <= TURRET; kind += 2) {
            for (int number = 0; number < 3 * ROBOTS; number++) {
                Robot robot = new Robot(kind, 1, number, "blocked one way");
                robot.start();
                double at = kind == LIFT ? 12 : 0;
                robot.goTo(at);
                robot.run(6);
                robot.real.held = true;
                double push = 2.2 / KP[kind]; // hard, but it is not switched off
                robot.goTo(at + push);
                robot.run(6);
                assertNotNull(robot.name, robot.notice());
                robot.real.held = false;
                robot.goTo(at - push);
                robot.run(6);
                assertNull(robot.name, robot.problem());
                assertEquals(robot.name, at - push, robot.real.position, 2 * robot.tolerance());
            }
        }
    }

    /** With a dead encoder every button asks for a little more: all pushes together end before the top stop. */
    @Test
    public void growingGoalsDoNotTakeADeadLiftToItsStop() {
        for (int number = 0; number < 6 * ROBOTS; number++) {
            Robot robot = new Robot(LIFT, 1, number, "growing goals");
            robot.start();
            robot.goTo(robot.between(8, 22));
            robot.run(6);
            robot.real.deadCount = robot.real.positionTicks();
            for (double goal = robot.reads() + 0.6; goal < 25; goal += 0.6) {
                robot.goTo(goal);
                robot.run(1);
            }
            assertEquals(robot.name + " pushes on its end stop", 0, robot.real.onStop, 0.2);
        }
    }

    /**
     * Its encoder died while it rested below its highest point, and the driver presses the score button every 2 seconds.
     * After the move itself, three presses may each give a short push, and the later ones none. (From about 90 degrees on, the move and these
     * pushes together can still take the arm over its highest point.)
     */
    @Test
    public void pressingAgainDoesNotTakeAnArmWithADeadEncoderOverTheTop() {
        for (double loop : new double[]{0.02, 0.05, 0.1}) {
            for (double faster : new double[]{0.8, 1, 1.2}) {
                for (double at = 81; at <= 108; at += 3) {
                    Lift.forgetZero();
                    Arm.forgetZero();
                    Plant real = new Plant(ARM, RobotConstants.Mechanisms.Arm.TICKS_PER_DEG);
                    real.kv /= faster;
                    real.friction = 0.1;
                    Arm arm = new Arm(real);
                    arm.goTo(at);
                    for (double t = 0; t < 8; t += loop) step(arm, real, loop);
                    real.deadCount = real.positionTicks();
                    double reads = arm.position();
                    String name = loop + " s loops, motor x" + faster + ", at rest at " + at + ": ";
                    // one that sinks to its switch sets zero there, and starts again
                    for (int press = 0; press < 20 && arm.position() == reads; press++) {
                        arm.goTo(Arm.Setpoint.SCORE);
                        for (double t = 0; t < 2 && arm.position() == reads; t += loop) {
                            step(arm, real, loop);
                            if (press > 3 && arm.position() == reads) assertEquals(name + "press " + press + " pushes", 0, real.volts, 0.6);
                        }
                        if (at <= 87 && faster <= 1) {
                            assertTrue(name + "press " + press + " took it to " + real.position, real.position < 150);
                        }
                    }
                    assertTrue(name + "it says what to do", arm.position() != reads
                            || (arm.problem() + arm.notice()).contains("rehome or press INIT again"));
                }
            }
        }
    }

    private void step(Arm arm, Plant real, double loop) {
        arm.update();
        real.step(loop);
        clock.advance(loop);
    }

    /**
     * The arm's weight pulls it over when it gets past its highest point, so it must stop before that. This is an arm as its
     * gains say, sent straight up. (With a motor 25% faster than kV says, it can still fall over.)
     */
    @Test
    public void anArmWhoseEncoderDiesOnTheWayUpDoesNotFallOverTheTop() {
        for (double loop : new double[]{0.02, 0.05}) {
            for (double slower : new double[]{1, 1.2}) {
                for (double at = 20; at <= 114; at += 2) {
                    Lift.forgetZero();
                    Arm.forgetZero();
                    Plant real = new Plant(ARM, RobotConstants.Mechanisms.Arm.TICKS_PER_DEG);
                    real.kv *= slower;
                    real.friction = 0.1;
                    Arm arm = new Arm(real);
                    boolean dead = false;
                    double highest = 0;
                    arm.goTo(Arm.Setpoint.SCORE);
                    for (double t = 0; t < 20; t += loop) {
                        arm.update();
                        real.step(loop);
                        clock.advance(loop);
                        if (!dead && real.position >= at) {
                            dead = true;
                            real.deadCount = real.positionTicks();
                        }
                        highest = Math.max(highest, real.position);
                    }
                    assertTrue("it got to " + at, dead);
                    assertTrue(loop + " s loops, died at " + at + ": it went to " + highest, highest < 150);
                }
            }
        }
    }
}
