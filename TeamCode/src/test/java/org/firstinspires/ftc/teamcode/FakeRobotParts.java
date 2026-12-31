// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticDrivetrains;
import com.kinetic.auto.KineticProject;
import com.qualcomm.hardware.motors.GoBILDA5202Series;

import org.firstinspires.ftc.teamcode.hardware.Backends;
import org.firstinspires.ftc.teamcode.hardware.HardwareSelection;
import org.firstinspires.ftc.teamcode.hardware.Inventory;
import org.firstinspires.ftc.teamcode.hardware.SetupReport;
import org.firstinspires.ftc.teamcode.subsystems.Leds;
import org.firstinspires.ftc.teamcode.subsystems.drive.Drive;
import org.firstinspires.ftc.teamcode.subsystems.drive.DriveIO;
import org.firstinspires.ftc.teamcode.subsystems.localization.Localizer;
import org.firstinspires.ftc.teamcode.subsystems.localization.VisionCorrection;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Arm;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Claw;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Lift;
import org.firstinspires.ftc.teamcode.subsystems.mechanisms.Turret;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;
import org.firstinspires.ftc.teamcode.subsystems.vision.VisionIO;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * Robot parts for unit tests: a setup report from a fake configuration ({@link #inventory}, every default name, so it
 * passes; a test may replace it) and the selection RobotConstants and the library's default project give, fake hubs,
 * a fake localizer, a fake camera behind the real {@link Vision}, a fake drive IO behind the real {@link Drive} that
 * {@link Backends} picks for {@link #project}'s drivetrain (with no telemetry), real mechanisms on fake IOs, and a
 * fake light. Each fake
 * records what it does, in order, in {@link #events} while {@link #recording} is true (the strings are constants, so
 * recording allocates nothing once the list has room). A mechanism named in {@link #missing} throws as
 * {@code hardwareMap.get} does for a missing device; {@link #built} lists every mechanism Robot asked for.
 */
final class FakeRobotParts implements Robot.Parts {
    final List<String> events = new ArrayList<String>(4096);
    boolean recording = true;
    final Set<String> missing = new HashSet<String>();
    final List<String> built = new ArrayList<String>();
    /** True: the camera is not in the configuration (Vision.create turns vision off). */
    boolean cameraMissing;
    /** The active configuration {@link #setup()} checks: every default name, the drive motors as goBILDA types. */
    Inventory inventory = defaultInventory();
    /** RobotConstants.Hardware constants that {@link #setup()} reads with another name. */
    final Map<String, String> renamed = new HashMap<String, String>();
    /** The Auto Builder project: the library's defaults (mecanum); a test may set a tank or X-drive project. */
    KineticProject project = KineticProject.defaults();
    /** How many times Robot asked for the setup report. */
    int setups;
    /** How many times Robot asked for any other part (hubs, localizer, drive, vision, a mechanism, the light). */
    int partsAsked;
    /** {@link #partsAsked} when Robot first asked for the setup report (-1 before it did). */
    int partsAskedBeforeSetup = -1;

    final FakeHub[] hubs;
    final FakeLocalizer localizer = new FakeLocalizer();
    final FakeCamera camera = new FakeCamera();
    final FakeDriveIO driveIO = new FakeDriveIO();
    final FakeLight light = new FakeLight();
    final FakeIntakeIO intakeIO = new FakeIntakeIO();
    final FakeFlywheelIO flywheelIO = new FakeFlywheelIO();

    FakeRobotParts(int hubCount) {
        hubs = new FakeHub[hubCount];
        for (int i = 0; i < hubCount; i++) hubs[i] = new FakeHub(i);
    }

    void record(String event) {
        if (recording) events.add(event);
    }

    int count(String event) {
        int n = 0;
        for (String e : events) {
            if (e.equals(event)) n++;
        }
        return n;
    }

    /** A configuration with every RobotConstants.Hardware drive and odometry name, as the template's README sets up. */
    static Inventory defaultInventory() {
        return defaultBuilder().build();
    }

    static Inventory.Builder defaultBuilder() {
        Inventory.MotorType gobilda = Inventory.MotorType.ofSdkClass(GoBILDA5202Series.class);
        return Inventory.builder()
                .motors(gobilda, RobotConstants.Hardware.FRONT_LEFT, RobotConstants.Hardware.FRONT_RIGHT,
                        RobotConstants.Hardware.BACK_LEFT, RobotConstants.Hardware.BACK_RIGHT)
                .motors(null, RobotConstants.Hardware.PAR_LEFT, RobotConstants.Hardware.PAR_RIGHT,
                        RobotConstants.Hardware.PERP)
                .imu(RobotConstants.Hardware.IMU)
                .pinpoint(RobotConstants.Hardware.PINPOINT)
                .otos(RobotConstants.Hardware.OTOS);
    }

    // ------------------------------------------------------------------------------------------------ Parts

    @Override
    public SetupReport setup() {
        if (setups++ == 0) partsAskedBeforeSetup = partsAsked;
        return SetupReport.build(selection(), inventory, null, renamed);
    }

    @Override
    public Robot.Hub[] hubs() {
        partsAsked++;
        return hubs;
    }

    @Override
    public Localizer localizer() {
        partsAsked++;
        return localizer;
    }

    /** The selection RobotConstants, {@link #project}, and {@link #inventory} give. */
    HardwareSelection selection() {
        return HardwareSelection.resolve(HardwareSelection.Inputs.fromConstants(project), inventory);
    }

    @Override
    public Drive drive(KineticDrivetrains.PoseSource poseSource) {
        partsAsked++;
        boolean backPair = inventory.hasMotor(RobotConstants.Hardware.BACK_LEFT)
                && inventory.hasMotor(RobotConstants.Hardware.BACK_RIGHT);
        return Backends.drive(Backends.requireDrive(selection()), driveIO, backPair, poseSource, project, null);
    }

    @Override
    public Vision vision(Localizer l) {
        partsAsked++;
        if (!cameraMissing) return new Vision(camera, Vision.WEBCAM, l);
        return Vision.create(new Vision.Backends() {
            @Override
            public VisionIO limelight() {
                throw new IllegalArgumentException("no limelight");
            }

            @Override
            public VisionIO webcam() {
                throw new IllegalArgumentException("no webcam");
            }
        }, l);
    }

    private void build(String name) {
        partsAsked++;
        built.add(name);
        if (missing.contains(name)) {
            throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name.toLowerCase()
                    + "Motor\" and type DcMotorEx");
        }
    }

    @Override
    public Lift lift() {
        build("Lift");
        return new Lift(new Lift.LiftIO() {
            @Override
            public double positionTicks() {
                record("lift.read");
                return 0;
            }

            @Override
            public double velocityTicksPerSec() {
                return 0;
            }

            @Override
            public boolean limitPressed() {
                return true;
            }

            @Override
            public double batteryVolts() {
                return 12;
            }

            @Override
            public void setPower(double power) {
                // a fake motor
            }
        });
    }

    @Override
    public Arm arm() {
        build("Arm");
        return new Arm(new Arm.ArmIO() {
            @Override
            public void updateInputs(Arm.ArmInputs inputs) {
                record("arm.read");
                inputs.batteryVolts = 12;
                inputs.limitPressed = true;
            }

            @Override
            public void setVolts(double volts) {
                // a fake motor
            }
        });
    }

    @Override
    public Flywheel flywheel() {
        build("Flywheel");
        return new Flywheel(flywheelIO);
    }

    @Override
    public Turret turret() {
        build("Turret");
        return new Turret(new Turret.TurretIO() {
            @Override
            public double positionTicks() {
                record("turret.read");
                return 0;
            }

            @Override
            public double velocityTicksPerSec() {
                return 0;
            }

            @Override
            public double batteryVolts() {
                return 12;
            }

            @Override
            public void setPower(double power) {
                // a fake motor
            }
        });
    }

    @Override
    public Intake intake() {
        build("Intake");
        return new Intake(intakeIO);
    }

    @Override
    public Claw claw() {
        build("Claw");
        return new Claw(new Claw.ClawIO() {
            @Override
            public void setPosition(double position) {
                record("claw.write");
            }
        });
    }

    @Override
    public Leds leds() {
        partsAsked++;
        return new Leds(light);
    }

    // ------------------------------------------------------------------------------------------------ fakes

    final class FakeHub implements Robot.Hub {
        private final String event;
        boolean answers = true;

        FakeHub(int index) {
            event = "hub" + index + ".readAll";
        }

        @Override
        public void read() {
            record(event);
        }

        @Override
        public boolean answers() {
            return answers;
        }

        @Override
        public String name() {
            return "a fake hub";
        }
    }

    /** A localizer that holds whatever pose it is given. */
    final class FakeLocalizer implements Localizer {
        final double[] pose = new double[3];
        final double[] velocity = new double[3];
        final VisionCorrection correction = new VisionCorrection();
        int setPoses;
        boolean lost;
        String podWarning;
        double[] askedMotion;
        double[] measuredMotion;
        /** Runs inside publish() (tests check what is published by then). */
        Runnable onPublish;

        @Override
        public void update() {
            record("localizer.update");
        }

        @Override
        public double[] pose() {
            return pose;
        }

        @Override
        public double[] velocity() {
            return velocity;
        }

        @Override
        public void setPose(double x, double y, double headingRad) {
            record("localizer.setPose");
            setPoses++;
            pose[0] = x;
            pose[1] = y;
            pose[2] = headingRad;
            correction.clearHistory();
        }

        @Override
        public void reset() {
            setPose(0, 0, 0);
        }

        @Override
        public String type() {
            return "fake";
        }

        @Override
        public String status() {
            return lost ? "POSE LOST: a test" : "READY";
        }

        @Override
        public boolean poseLost() {
            return lost;
        }

        @Override
        public boolean headingLost() {
            return lost;
        }

        @Override
        public void driveMotion(double[] powers, double[] wheels) {
            askedMotion = powers;
            measuredMotion = wheels;
        }

        @Override
        public String podWarning() {
            return podWarning;
        }

        @Override
        public VisionCorrection visionCorrection() {
            return correction;
        }

        @Override
        public KineticDrivetrains.PoseSource asPoseSource() {
            return new KineticDrivetrains.PoseSource() {
                @Override
                public double[] pose() {
                    return new double[]{pose[0], pose[1], pose[2]};
                }

                @Override
                public void setPose(double x, double y, double headingRad) {
                    FakeLocalizer.this.setPose(x, y, headingRad);
                }
            };
        }

        @Override
        public void publish() {
            record("localizer.publish");
            if (onPublish != null) onPublish.run();
        }
    }

    /** A camera that sees no tag; its status alternates between two words, so a test can tell loops apart. */
    final class FakeCamera implements VisionIO {
        static final String EVEN = "NO_TAGS";
        static final String ODD = "OK";
        /** The robot pose the camera measures, {x, y, heading} in the FTC frame; null: no tag in view. */
        double[] sees;
        /** A tag is in view, but nobody knows where it is on the field. */
        boolean seesUnplacedTag;
        int reads;
        /** What the camera says instead of {@link #EVEN} and {@link #ODD}. */
        String status;
        boolean stopped;
        boolean failing;
        /** The heading the robot told the camera; "not a number" when the camera has to measure it. */
        double heading;

        @Override
        public void setRobotHeading(double ftcHeadingDeg) {
            heading = ftcHeadingDeg;
            record("vision.heading");
        }

        @Override
        public void updateInputs(Inputs inputs) {
            record("vision.read");
            reads++;
            inputs.clearTarget();
            inputs.connected = true;
            inputs.fresh = true;
            inputs.status = status != null ? status : reads % 2 == 0 ? EVEN : ODD;
            inputs.valid = sees != null || seesUnplacedTag;
            if (inputs.valid) inputs.addTag(3);
            if (sees == null) return;
            inputs.hasPose = true;
            inputs.poseTagCount = 1;
            inputs.frame = "ftc";
            inputs.x = sees[0];
            inputs.y = sees[1];
            inputs.headingRad = sees[2];
        }

        @Override
        public void stop() {
            stopped = true;
            if (failing) throw new IllegalStateException("the camera does not answer");
        }
    }

    final class FakeDriveIO implements DriveIO {
        double[] powers = new double[4];
        boolean failing;

        @Override
        public void setPowers(double fl, double fr, double bl, double br) {
            if (failing) throw new IllegalStateException("the hub does not answer");
            record("drive.write");
            powers[0] = fl;
            powers[1] = fr;
            powers[2] = bl;
            powers[3] = br;
        }

        @Override
        public void readVelocities(double[] out) {
            record("drive.read");
            for (int i = 0; i < 4; i++) out[i] = 0;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }
    }

    final class FakeIntakeIO implements Intake.IntakeIO {
        double power;
        double distanceCm = Double.NaN;

        @Override
        public void setPower(double p) {
            power = p;
        }

        @Override
        public double pieceDistanceCm() {
            record("intake.read");
            return distanceCm;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }
    }

    final class FakeFlywheelIO implements Flywheel.FlywheelIO {
        double power;

        @Override
        public double positionTicks() {
            record("flywheel.read");
            return 0;
        }

        @Override
        public double velocityTicksPerSec() {
            return 0;
        }

        @Override
        public double batteryVolts() {
            return 12;
        }

        @Override
        public void setPower(double p) {
            power = p;
        }
    }

    final class FakeLight implements Leds.Light {
        double position = Double.NaN;
        int writes;

        @Override
        public void setPosition(double p) {
            record("light.write");
            position = p;
            writes++;
        }
    }
}
