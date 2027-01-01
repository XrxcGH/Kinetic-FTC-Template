// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.subsystems.vision;

import org.firstinspires.ftc.robotcore.external.matrices.VectorF;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.Quaternion;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.ExampleConstants;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMemberMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** What the webcam backend makes of the SDK's detections. */
public class WebcamAprilTagVisionIOTest {
    private static final Quaternion TURNED = new Quaternion(0.5f, -0.5f, -0.5f, 0.5f, 0);
    private static final Quaternion NOT_TURNED = new Quaternion(1, 0, 0, 0, 0);

    private final ExampleConstants constants = new ExampleConstants();

    @Before
    public void setUp() {
        constants.install();
    }

    @After
    public void tearDown() {
        constants.restore();
    }

    private static AprilTagDetection tag(int id, double rangeIn, double x, VectorF place, Quaternion turned) {
        return new AprilTagSingleDetection(id, 0, 50, null, null,
                new AprilTagMetadata(id, "tag " + id, 4, place, DistanceUnit.INCH, turned),
                new AprilTagPoseFtc(0, rangeIn, 0, 0, 0, 0, rangeIn, 0, 0), null,
                new Pose3D(new Position(DistanceUnit.INCH, x, 40, 0, 0),
                        new YawPitchRollAngles(AngleUnit.DEGREES, 90, 0, 0, 0)), 1, DistanceUnit.INCH);
    }

    private static VisionIO.Inputs read(AprilTagDetection... detections) {
        VisionIO.Inputs in = new VisionIO.Inputs();
        WebcamAprilTagVisionIO.readFrame(Arrays.asList(detections), 2, in);
        return in;
    }

    /** The fusion trusts a pose from several tags much more, so a pose from the closest one must not count as that. */
    @Test
    public void thePoseOfTheClosestTagCountsAsOneTag() {
        VectorF place = new VectorF(-70, 46, 5);
        AprilTagDetection far = tag(16, 100, -20, place, TURNED);
        AprilTagDetection near = tag(11, 40, -30, place, TURNED);
        for (VisionIO.Inputs in : new VisionIO.Inputs[]{read(far, near), read(near, far)}) {
            assertEquals(2, in.tagCount);
            assertTrue(in.hasPose);
            assertEquals(-30, in.x, 1e-6);
            assertEquals(1, in.poseTagCount);
            assertEquals("40 in to the camera, which is 6 in from the robot's center", 46, in.avgRangeIn, 1e-6);
        }
    }

    /** The SDK gives a group of tags as one detection without an id. */
    @Test
    public void aGroupOfTagsCountsAsOneTag() {
        AprilTagClusterMetadata group = new AprilTagClusterMetadata(new ArrayList<AprilTagClusterMemberMetadata>(
                Arrays.asList(new AprilTagClusterMemberMetadata(1, new VectorF(0, 0, 0), 4),
                        new AprilTagClusterMemberMetadata(2, new VectorF(6, 0, 0), 4))),
                "group", "group", new VectorF(0, 0, 0), DistanceUnit.INCH, NOT_TURNED);
        VisionIO.Inputs in = read(new AprilTagClusterDetection(50, group, DistanceUnit.INCH,
                new AprilTagPoseFtc(0, 40, 0, 0, 0, 0, 40, 0, 0), null, null, 1));
        assertTrue(in.valid);
        assertEquals(1, in.tagCount);
        assertEquals(0, in.tagIdCount);
        assertFalse(in.hasPose);
    }

    @Test
    public void aTagWithoutAFieldPositionGivesNoPose() {
        VisionIO.Inputs in = read(tag(30, 40, -30, new VectorF(0, 0, 0), NOT_TURNED));
        assertTrue(in.valid);
        assertEquals(1, in.tagCount);
        assertFalse(in.hasPose);
        assertEquals(0, in.poseTagCount);
    }
}