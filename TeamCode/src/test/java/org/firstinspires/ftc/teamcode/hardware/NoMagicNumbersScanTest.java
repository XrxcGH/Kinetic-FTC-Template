// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * Derived and Resolved hold no number of their own: outside comments and strings, the only numeric literals are 0, 1,
 * and the unit conversions 25.4 (mm per inch), 60 (seconds per minute), and 360 (degrees per turn); pi is
 * {@code Math.PI}. Every other number comes from Catalog, the SDK, a library constant, or a field.
 */
public class NoMagicNumbersScanTest {
    /** The hardware package's folder (New project may move the package, and the files move with it). */
    private static final String DIR = "TeamCode/src/main/java/"
            + Derived.class.getPackage().getName().replace('.', '/') + "/";
    private static final Set<Double> ALLOWED = new HashSet<Double>(Arrays.asList(0.0, 1.0, 25.4, 60.0, 360.0));
    private static final Pattern NUMBER =
            Pattern.compile("(?<![\\w.])(\\d+(?:\\.\\d*)?(?:[eE][-+]?\\d+)?)[fFdDlL]?(?![\\w.])");

    /** The source with comments, strings, and character literals blanked out. */
    static String code(String source) {
        StringBuilder out = new StringBuilder(source.length());
        int i = 0;
        int n = source.length();
        while (i < n) {
            char c = source.charAt(i);
            if (c == '/' && i + 1 < n && source.charAt(i + 1) == '/') {
                while (i < n && source.charAt(i) != '\n') i++;
            } else if (c == '/' && i + 1 < n && source.charAt(i + 1) == '*') {
                int end = source.indexOf("*/", i + 2);
                i = end < 0 ? n : end + 2;
                out.append(' ');
            } else if (c == '"' || c == '\'') {
                i++;
                while (i < n && source.charAt(i) != c) {
                    if (source.charAt(i) == '\\') i++;
                    i++;
                }
                i++;
                out.append(c).append(c);
            } else {
                out.append(c);
                i++;
            }
        }
        return out.toString();
    }

    private static List<String> magicNumbers(String file) {
        String code = code(TemplateAssets.read(TemplateAssets.file(DIR + file)));
        List<String> found = new ArrayList<String>();
        Matcher m = NUMBER.matcher(code);
        while (m.find()) {
            if (!ALLOWED.contains(Double.parseDouble(m.group(1)))) found.add(m.group());
        }
        return found;
    }

    @Test
    public void derivedHoldsOnlyUnitConversions() {
        assertEquals(new ArrayList<String>(), magicNumbers("Derived.java"));
    }

    @Test
    public void resolvedHoldsNoNumbers() {
        assertEquals(new ArrayList<String>(), magicNumbers("Resolved.java"));
    }

    @Test
    public void theScanFindsANumber() {
        assertTrue(NUMBER.matcher(code("double x = 0.5 * y;")).find());
        assertFalse(NUMBER.matcher(code("x = y2; // 7\n/* 3.5 */ s = \"12\"; c = '9';")).find());
    }
}
