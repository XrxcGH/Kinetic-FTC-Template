// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import java.io.File;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * Test helper for the docs: reads one section of a Markdown file and returns the rows of its first table whose first
 * cell is a code span, as a map from that cell to the second cell with its code span marks removed.
 */
final class DocsTables {
    private static final Pattern ROW = Pattern.compile("^\\|\\s*`([^`]+)`\\s*\\|\\s*`?([^|`]*?)`?\\s*\\|.*$");

    private DocsTables() {
    }

    /** A docs file by its path from the project root. */
    static File doc(String rel) {
        return TemplateAssets.file(rel);
    }

    /** The text of one "## " section: from its heading to the next "## " heading (or the end). */
    static String section(String markdown, String heading) {
        String[] lines = markdown.replace("\r\n", "\n").split("\n");
        StringBuilder out = new StringBuilder();
        boolean in = false;
        for (String line : lines) {
            if (line.startsWith("## ")) {
                if (in) break;
                in = line.substring(3).trim().equals(heading);
                continue;
            }
            if (in) out.append(line).append('\n');
        }
        if (out.length() == 0) throw new IllegalStateException("No section \"" + heading + "\" in the file");
        return out.toString();
    }

    /** Rows of the section's tables, in order: first cell (a code span) to second cell. A repeated key is an error. */
    static Map<String, String> rows(String sectionText) {
        Map<String, String> out = new LinkedHashMap<String, String>();
        for (String line : sectionText.split("\n")) {
            Matcher m = ROW.matcher(line);
            if (!m.matches()) continue;
            if (out.put(m.group(1), m.group(2).trim()) != null) {
                throw new IllegalStateException("Row \"" + m.group(1) + "\" appears twice");
            }
        }
        return out;
    }
}
