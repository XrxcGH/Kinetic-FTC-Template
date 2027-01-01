// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeSet;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

/**
 * docs/HARDWARE.md agrees with the code: its configuration names table is {@code RobotConstants.Hardware} (same
 * constants, same names; the shipped template only, so a team can rename its devices), and its drive motor and odometry
 * pod tables are {@link Catalog}'s rows.
 */
public class DocsHardwareTableTest {
    private static String hardwareDoc() {
        return TemplateAssets.read(DocsTables.doc("docs/HARDWARE.md"));
    }

    /** Every public static String constant of RobotConstants.Hardware, by field name, in declaration order. */
    private static Map<String, String> hardwareConstants() throws IllegalAccessException {
        Map<String, String> out = new LinkedHashMap<String, String>();
        for (Field f : RobotConstants.Hardware.class.getDeclaredFields()) {
            int mod = f.getModifiers();
            if (!Modifier.isPublic(mod) || !Modifier.isStatic(mod) || f.getType() != String.class) continue;
            out.put(f.getName(), (String) f.get(null));
        }
        return out;
    }

    @Test
    public void configurationNamesTableEqualsRobotConstantsHardware() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, String> doc = DocsTables.rows(DocsTables.section(hardwareDoc(), "Configuration names"));
        Map<String, String> code = hardwareConstants();
        assertEquals("Constants in the table against RobotConstants.Hardware",
                new TreeSet<String>(code.keySet()), new TreeSet<String>(doc.keySet()));
        for (Map.Entry<String, String> e : code.entrySet()) {
            assertEquals("The name of " + e.getKey() + TemplateAssets.SET_NUMBER, e.getValue(),
                    doc.get(e.getKey()));
        }
    }

    @Test
    public void everyRowSaysWhenTheDeviceIsNeeded() {
        // each row has a fourth cell, so a device never goes without saying when it is needed
        Pattern row = Pattern.compile("^\\|\\s*`[A-Z_]+`\\s*\\|[^|]*\\|[^|]*\\|\\s*(\\S[^|]*?)\\s*\\|$");
        int rows = 0;
        for (String line : DocsTables.section(hardwareDoc(), "Configuration names").split("\n")) {
            if (!line.startsWith("| `")) continue;
            rows++;
            Matcher m = row.matcher(line);
            assertTrue("Row has a Needed when cell: " + line, m.matches());
        }
        assertTrue(rows > 0);
    }

    @Test
    public void driveMotorTableEqualsTheCatalog() {
        Map<String, String[]> table = new LinkedHashMap<String, String[]>();
        Pattern row = Pattern.compile("^\\|\\s*`([a-z0-9-]+)`\\s*\\|\\s*([0-9.]+)\\s*\\|\\s*([0-9.]+)\\s*\\|$");
        for (String line : DocsTables.section(hardwareDoc(), "Drive motor ids").split("\n")) {
            Matcher m = row.matcher(line);
            if (m.matches()) table.put(m.group(1), new String[]{m.group(2), m.group(3)});
        }
        List<String> ids = new ArrayList<String>();
        for (Catalog.Motor motor : Catalog.motors()) ids.add(motor.id);
        assertEquals("Motor ids in the table, in order, against Catalog", ids, new ArrayList<String>(table.keySet()));
        for (Catalog.Motor motor : Catalog.motors()) {
            String[] cells = table.get(motor.id);
            assertEquals("Ticks of " + motor.id, motor.countsPerRev, Double.parseDouble(cells[0]), 1e-9);
            assertEquals("Free speed of " + motor.id, motor.freeRpm, Double.parseDouble(cells[1]), 1e-9);
        }
    }

    @Test
    public void odometryPodTableEqualsTheSdkPods() {
        Pattern row = Pattern.compile("^\\|\\s*`([a-z0-9-]+)`\\s*\\|\\s*([0-9.]+)\\s*\\|\\s*([0-9.]+)\\s*\\|$");
        int found = 0;
        for (String line : DocsTables.section(hardwareDoc(), "Odometry pod ids").split("\n")) {
            Matcher m = row.matcher(line);
            if (!m.matches()) continue;
            Catalog.Pod pod = Catalog.Pod.of(m.group(1));
            assertNotNull("A pod with the id " + m.group(1), pod);
            assertEquals("Ticks per mm of " + pod.id, pod.ticksPerMm, Double.parseDouble(m.group(2)), 0.001);
            assertEquals("Ticks per inch of " + pod.id, pod.ticksPerMm * 25.4, Double.parseDouble(m.group(3)), 0.01);
            found++;
        }
        assertEquals("Every pod has a row", Catalog.Pod.values().length, found);
    }
}
