package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.junit.Test;

import java.util.Arrays;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

/** Localizers: the type ids are Drive Tuning's, the default is one of them, and an unknown id is refused. */
public class LocalizersTest {
    @Test
    public void typeIdsAreDriveTuningIds() {
        // DriveLocalizerKind in Kinetic's protocol.ts, the ids RobotConstantsTest allows
        assertArrayEquals(new String[]{"pinpoint", "otos", "deadWheels3", "deadWheels2"}, Localizers.TYPES);
        assertTrue(Arrays.asList(Localizers.TYPES).contains(RobotConstants.Localizer.TYPE));
    }

    @Test
    public void unknownTypeIsRefusedBeforeTouchingHardware() {
        for (String bad : new String[]{"Pinpoint", "driveEncoders", "", null}) {
            try {
                Localizers.create(null, bad);
                fail("expected IllegalArgumentException for " + bad);
            } catch (IllegalArgumentException e) {
                assertTrue(e.getMessage(), e.getMessage().contains("pinpoint, otos, deadWheels3, or deadWheels2"));
            }
        }
    }
}
