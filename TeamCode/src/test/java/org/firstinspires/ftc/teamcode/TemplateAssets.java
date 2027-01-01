// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Map;

/**
 * Test helper: finds the project root and the Kinetic asset folder (TeamCode/src/main/assets/kinetic), reads files as
 * UTF-8 text, and parses JSON with the Kinetic library's own reader ({@code com.kinetic.auto.AutoJson}, the one
 * KineticProject and KineticAutoFile use).
 */
public final class TemplateAssets {
    private static final Charset UTF8 = Charset.forName("UTF-8");
    /** The asset folder, from the project root. */
    public static final String ASSET_DIR = "TeamCode/src/main/assets/kinetic";
    /** The team-number placeholder in RobotConstants.Team.NUMBER, which New project replaces. */
    public static final String TEMPLATE_TEAM_NUMBER = "00000";
    /** The Assume message of a check that applies only to the template as shipped. */
    public static final String TEMPLATE_ONLY = "checks the template as shipped; this project has its own team number";

    /** Ends the message of a check that a team's own names, buttons, and numbers fail while the number is not set. */
    public static final String SET_NUMBER =
            " (your own project? Set RobotConstants.Team.NUMBER, then this check is skipped)";

    private TemplateAssets() {
    }

    /**
     * True while RobotConstants still has the placeholder team number: the template as shipped, before New project
     * sets the team values. Checks that only the shipped template must pass (generic names only, the example files,
     * and the placeholders still in place) run only then, so a team's own project keeps passing its unit tests (and
     * its CI) after New project and as the team changes its files.
     */
    public static boolean isUnsetTemplate() {
        return TEMPLATE_TEAM_NUMBER.equals(RobotConstants.Team.NUMBER);
    }

    /** The project root: the folder that holds TeamCode (a unit test's working folder is TeamCode itself). */
    public static File root() {
        File here = new File(System.getProperty("user.dir")).getAbsoluteFile();
        if (new File(here, "src/main/assets").isDirectory()) return here.getParentFile();
        if (new File(here, ASSET_DIR).isDirectory()) return here;
        throw new IllegalStateException("Cannot find " + ASSET_DIR + " from " + here);
    }

    /** A file by its path from the project root ('/' separators). */
    public static File file(String rel) {
        return new File(root(), rel);
    }

    /** A file in the Kinetic asset folder. */
    public static File asset(String rel) {
        return file(ASSET_DIR + "/" + rel);
    }

    /** The files in an asset subfolder with this extension, sorted by name (empty when the folder is missing). */
    public static List<File> assets(String folder, String extension) {
        File[] all = asset(folder).listFiles();
        List<File> out = new ArrayList<File>();
        if (all == null) return out;
        Arrays.sort(all);
        for (File f : all) {
            if (f.isFile() && f.getName().endsWith(extension)) out.add(f);
        }
        return out;
    }

    /** Every file under the asset folder, depth first, sorted by name. */
    public static List<File> allAssets() {
        List<File> out = new ArrayList<File>();
        collect(asset(""), out);
        return out;
    }

    private static void collect(File dir, List<File> out) {
        File[] all = dir.listFiles();
        if (all == null) return;
        Arrays.sort(all);
        for (File f : all) {
            if (f.isDirectory()) collect(f, out);
            else out.add(f);
        }
    }

    /** The file's name without its extension. */
    public static String baseName(File f) {
        String n = f.getName();
        int dot = n.lastIndexOf('.');
        return dot < 0 ? n : n.substring(0, dot);
    }

    public static String read(File f) {
        InputStream in = null;
        try {
            in = new FileInputStream(f);
            ByteArrayOutputStream out = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            for (int n = in.read(buf); n > 0; n = in.read(buf)) out.write(buf, 0, n);
            return new String(out.toByteArray(), UTF8);
        } catch (IOException e) {
            throw new IllegalStateException("Cannot read " + f + ": " + e.getMessage(), e);
        } finally {
            if (in != null) {
                try {
                    in.close();
                } catch (IOException ignored) {
                    // nothing to do
                }
            }
        }
    }

    /** JSON text as an object, read by com.kinetic.auto.AutoJson.parseText (package-private, so by reflection). */
    @SuppressWarnings("unchecked")
    public static Map<String, Object> parse(String text) {
        try {
            Method m = Class.forName("com.kinetic.auto.AutoJson").getDeclaredMethod("parseText", String.class);
            m.setAccessible(true);
            return (Map<String, Object>) m.invoke(null, text);
        } catch (InvocationTargetException e) {
            Throwable cause = e.getCause();
            if (cause instanceof RuntimeException) throw (RuntimeException) cause;
            throw new IllegalStateException(cause);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("com.kinetic.auto.AutoJson.parseText is not reachable: " + e, e);
        }
    }

    /** An asset file parsed as a JSON object. */
    public static Map<String, Object> json(String rel) {
        return parse(read(asset(rel)));
    }

    @SuppressWarnings("unchecked")
    public static Map<String, Object> obj(Object v) {
        if (!(v instanceof Map)) throw new AssertionError("Not a JSON object: " + v);
        return (Map<String, Object>) v;
    }

    @SuppressWarnings("unchecked")
    public static List<Object> list(Object v) {
        if (!(v instanceof List)) throw new AssertionError("Not a JSON list: " + v);
        return (List<Object>) v;
    }
}
