// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * Only {@link Resolved} reads a derivable ticks field: outside comments and strings, no robot code
 * outside the {@code hardware} package names {@code Drive.TICKS_PER_REV}, {@code Localizer.PINPOINT_POD_TICKS_PER_MM},
 * or {@code Localizer.DEAD_WHEEL_TICKS_PER_IN}, because a reader that skipped {@code Resolved} would take a 0 ("derive")
 * as a real value. {@code RobotConstants} declares them, so it is skipped. The four mechanism ticks fields join this
 * list if they ever ship as 0.
 */
public class ResolvedReaderScanTest {
    private static final String ROOT = "TeamCode/src/main/java/"
            + RobotConstants.class.getPackage().getName().replace('.', '/') + "/";
    private static final Pattern READ = Pattern.compile(
            "\\b(Drive\\s*\\.\\s*TICKS_PER_REV|Localizer\\s*\\.\\s*PINPOINT_POD_TICKS_PER_MM"
                    + "|Localizer\\s*\\.\\s*DEAD_WHEEL_TICKS_PER_IN)\\b");

    private static void collect(File dir, List<File> out) {
        File[] files = dir.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f.isDirectory()) collect(f, out);
            else if (f.getName().endsWith(".java")) out.add(f);
        }
    }

    private static List<String> reads(String code) {
        List<String> found = new ArrayList<String>();
        Matcher m = READ.matcher(NoMagicNumbersScanTest.code(code));
        while (m.find()) found.add(m.group(1).replaceAll("\\s", ""));
        return found;
    }

    @Test
    public void noCodeOutsideHardwareReadsADerivableTicksField() {
        File root = TemplateAssets.file(ROOT);
        File hardware = new File(root, "hardware");
        List<File> files = new ArrayList<File>();
        collect(root, files);
        assertTrue("the scan finds the robot code", files.size() > 10);
        List<String> found = new ArrayList<String>();
        for (File f : files) {
            if (f.getParentFile().equals(hardware) || f.getName().equals("RobotConstants.java")) continue;
            for (String r : reads(TemplateAssets.read(f))) found.add(f.getName() + ": " + r);
        }
        assertEquals(new ArrayList<String>(), found);
    }

    @Test
    public void theScanFindsAReadButNotACommentOrString() {
        assertEquals(1, reads("double t = RobotConstants.Drive.TICKS_PER_REV;").size());
        assertEquals(1, reads("double t = Localizer . DEAD_WHEEL_TICKS_PER_IN;").size());
        assertFalse(reads("x(RobotConstants.Localizer.PINPOINT_POD_TICKS_PER_MM, MM);").isEmpty());
        assertTrue(reads("// Drive.TICKS_PER_REV\n/* Localizer.DEAD_WHEEL_TICKS_PER_IN */").isEmpty());
        assertTrue(reads("String s = \"Localizer.PINPOINT_POD_TICKS_PER_MM is 0\";").isEmpty());
        assertTrue("the flywheel's own field is not the drive's",
                reads("double t = RobotConstants.Mechanisms.Flywheel.TICKS_PER_REV;").isEmpty());
    }
}
