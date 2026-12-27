package org.firstinspires.ftc.teamcode.subsystems.mechanisms;

import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Random;

import static org.junit.Assert.assertEquals;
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
            return Double.isNaN(deadCount) ? Math.floor((position - zeroAt) * ticksPerUnit) : deadCount;
        }

        @Override
        public double velocityTicksPerSec() {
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
                        assertEquals(robot.name + " at " + real.position + " says that it did not reach " + goal, ARM, kind);
                        assertTrue(robot.name, press > 0 || robot.notice() != null);
                        robot.goTo(goal);
                        robot.run(5);
                    }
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
