// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertTrue;

/**
 * Every relative link in README.md and docs/*.md resolves: the file or folder exists, and a #fragment names a heading
 * of that Markdown file (GitHub's anchor rules). Links that start with http, https, or mailto are not checked.
 */
public class DocsLinksTest {
    private static final Pattern LINK = Pattern.compile("(?<!!)\\[[^\\]]*\\]\\(([^)\\s]+)\\)");

    private static List<File> markdownFiles() {
        List<File> out = new ArrayList<File>();
        File readme = TemplateAssets.file("README.md");
        if (readme.isFile()) out.add(readme);
        File[] docs = TemplateAssets.file("docs").listFiles();
        if (docs != null) {
            java.util.Arrays.sort(docs);
            for (File f : docs) {
                if (f.isFile() && f.getName().endsWith(".md")) out.add(f);
            }
        }
        return out;
    }

    /** GitHub's anchor for a heading: lower case, punctuation removed, spaces to hyphens. */
    static String anchor(String heading) {
        String h = heading.trim().toLowerCase(java.util.Locale.US).replace("`", "");
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < h.length(); i++) {
            char c = h.charAt(i);
            if (Character.isLetterOrDigit(c) || c == '-' || c == '_') sb.append(c);
            else if (c == ' ') sb.append('-');
        }
        return sb.toString();
    }

    private static Set<String> anchors(File md) {
        Set<String> out = new HashSet<String>();
        boolean fence = false;
        for (String line : TemplateAssets.read(md).replace("\r\n", "\n").split("\n")) {
            if (line.startsWith("```")) fence = !fence;
            if (fence) continue;
            Matcher m = Pattern.compile("^#{1,6}\\s+(.*)$").matcher(line);
            if (m.matches()) out.add(anchor(m.group(1)));
        }
        return out;
    }

    @Test
    public void everyRelativeLinkResolves() throws IOException {
        List<String> broken = new ArrayList<String>();
        int checked = 0;
        for (File md : markdownFiles()) {
            boolean fence = false;
            for (String line : TemplateAssets.read(md).replace("\r\n", "\n").split("\n")) {
                if (line.startsWith("```")) fence = !fence;
                if (fence) continue;
                Matcher m = LINK.matcher(line);
                while (m.find()) {
                    String target = m.group(1);
                    if (target.startsWith("http://") || target.startsWith("https://") || target.startsWith("mailto:")) {
                        continue;
                    }
                    checked++;
                    String path = target;
                    String fragment = null;
                    int hash = target.indexOf('#');
                    if (hash >= 0) {
                        path = target.substring(0, hash);
                        fragment = target.substring(hash + 1);
                    }
                    File file = path.isEmpty() ? md : new File(md.getParentFile(), path).getCanonicalFile();
                    if (!file.exists()) {
                        broken.add(md.getName() + ": " + target + " (no such file)");
                    } else if (fragment != null && file.isFile() && file.getName().endsWith(".md")
                            && !anchors(file).contains(fragment)) {
                        broken.add(md.getName() + ": " + target + " (no such heading in " + file.getName() + ")");
                    }
                }
            }
        }
        assertTrue("No relative links were found", checked > 0);
        assertTrue("Broken links: " + broken, broken.isEmpty());
    }
}
