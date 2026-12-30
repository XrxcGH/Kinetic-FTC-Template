// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.TreeSet;

import static org.junit.Assert.assertEquals;
import static org.junit.Assume.assumeTrue;

/**
 * docs/CONTROLS.md agrees with the code: its constants table lists every field of {@code RobotConstants.Controls}
 * with its default. It checks the shipped template only, so a team can pick its own buttons.
 */
public class DocsControlsTableTest {
    @Test
    public void constantsTableEqualsRobotConstantsControls() throws Exception {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Map<String, String> doc = DocsTables.rows(DocsTables.section(
                TemplateAssets.read(DocsTables.doc("docs/CONTROLS.md")), "Constants"));
        Map<String, Object> code = new LinkedHashMap<String, Object>();
        for (Field f : RobotConstants.Controls.class.getDeclaredFields()) {
            int mod = f.getModifiers();
            if (Modifier.isPublic(mod) && Modifier.isStatic(mod)) code.put(f.getName(), f.get(null));
        }
        assertEquals("Constants in the table against RobotConstants.Controls",
                new TreeSet<String>(code.keySet()), new TreeSet<String>(doc.keySet()));
        for (Map.Entry<String, Object> e : code.entrySet()) {
            Object value = e.getValue();
            String message = "Default of " + e.getKey() + TemplateAssets.SET_NUMBER;
            String cell = doc.get(e.getKey());
            if (value instanceof Double) {
                assertEquals(message, (Double) value, Double.parseDouble(cell), 1e-9);
            } else if (value instanceof Integer) {
                assertEquals(message, (int) (Integer) value, Integer.parseInt(cell));
            } else {
                assertEquals(message, String.valueOf(value), cell);
            }
        }
    }
}
