// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode;

import com.kinetic.auto.KineticAutoFile;
import com.kinetic.auto.KineticAutoPlan;
import com.kinetic.auto.KineticFrames;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticProject;
import com.kinetic.auto.KineticTrajectory;
import com.kinetic.auto.KineticTrajectoryGenerator;

import org.firstinspires.ftc.teamcode.hardware.Catalog;
import org.junit.BeforeClass;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assume.assumeTrue;

/**
 * The example autos and the Auto Builder project the template ships:
 * <ul>
 *   <li>kinetic.project.json, every .kpath, and every .kauto load through the Kinetic library (KineticProject,
 *       KineticPath, and KineticAutoFile) with no warnings;</li>
 *   <li>every path can be driven for both alliances, and every auto fits in the 30-second AUTO period with no plan
 *       errors or warnings;</li>
 *   <li>the robot stays inside the field the whole way (its corners, not only its center);</li>
 *   <li>the autos reset the pose to their first path's start, so they run from any start tile on an empty field;</li>
 *   <li>and a scan of every asset file: generic names only. The only team-number-like text is the placeholder
 *       "00000", the project uses the plain field with no season key, and no text looks like a season pack id.</li>
 * </ul>
 * The checks of the template as shipped (the generic project, the example autos, and the generic-name scan) are skipped
 * once New project has set a team number ({@link TemplateAssets#isUnsetTemplate()}): a team's own project changes the
 * field, adds autos, and names things its own way, and every auto it adds still has to load, fit, and stay inside.
 */
public class AutoFilesTest {
    /** The AUTO period, in seconds. */
    private static final double AUTO_PERIOD_S = 30;
    private static final double EPS = 1e-6;
    private static final String[] ALLIANCES = KineticProject.ALLIANCES;
    /** The two example autos. */
    private static final String[] EXAMPLE_AUTOS = {"Drive forward and park", "Square test"};

    private static KineticProject project;
    private static final Map<String, KineticPath> PATHS = new LinkedHashMap<String, KineticPath>();
    private static final Map<String, KineticAutoFile> AUTOS = new LinkedHashMap<String, KineticAutoFile>();

    @BeforeClass
    public static void load() {
        List<String> warnings = new ArrayList<String>();
        project = KineticProject.parse(TemplateAssets.read(TemplateAssets.asset("kinetic.project.json")), warnings);
        assertTrue("project warnings: " + warnings, warnings.isEmpty());
        for (File f : TemplateAssets.assets("paths", ".kpath")) {
            String name = TemplateAssets.baseName(f);
            KineticPath p = KineticPath.parse(TemplateAssets.read(f), name, warnings);
            assertTrue(name + " warnings: " + warnings, warnings.isEmpty());
            PATHS.put(name, p);
        }
        for (File f : TemplateAssets.assets("autos", ".kauto")) {
            String name = TemplateAssets.baseName(f);
            KineticAutoFile a = KineticAutoFile.parse(TemplateAssets.read(f), name, warnings);
            assertTrue(name + " warnings: " + warnings, warnings.isEmpty());
            AUTOS.put(name, a);
        }
    }

    // ------------------------------------------------------------------------------------------------ project

    @Test
    public void theProjectIsAGenericMecanumRobotOnThePlainField() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        assertEquals("pedro", project.frame);
        assertEquals("plain", project.fieldPreset);
        assertEquals("mecanum", project.robot.drivetrain);
        assertTrue(project.holonomic);
        assertEquals(18, project.robot.widthIn, EPS);
        assertEquals(18, project.robot.lengthIn, EPS);
        assertTrue("no keep-outs", project.keepOut.isEmpty());
        assertTrue("no unknown top-level keys (no season key): " + project.extras.keySet(), project.extras.isEmpty());
        Map<String, Object> raw = TemplateAssets.json("kinetic.project.json");
        assertFalse("no season key", raw.containsKey("season"));
        // absent, holonomic follows the drivetrain (true for all but tank), so a tank needs only robot.drivetrain
        assertFalse("no holonomic key", raw.containsKey("holonomic"));
    }

    /** The 2026-2027 field repeats by a half turn: a mirror would send a red auto to the wrong places for blue. */
    @Test
    public void theOtherAlliancesVersionFitsThisSeasonsField() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        // centers of the red and the blue zone, in pedro inches: LOADING ZONE, then GARDEN
        double[][] zones = {{5.7865, 105.929, 135.5615, 35.419}, {11.919, 1.574, 129.429, 139.774}};
        for (double[] z : zones) {
            double[] blue = KineticFrames.flipPoint(project.allianceFlip, "pedro", project.fieldSizeIn, z[0], z[1]);
            assertEquals(z[2], blue[0], 0.01);
            assertEquals(z[3], blue[1], 0.01);
        }
    }

    // ------------------------------------------------------------------------------------------------ autos

    @Test
    public void theExampleAutosAreThere() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        for (String name : EXAMPLE_AUTOS) assertNotNull(name, AUTOS.get(name));
        assertFalse("paths", PATHS.isEmpty());
    }

    @Test
    public void theExampleAutosRunFromAnyStartTile() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        for (String name : EXAMPLE_AUTOS) {
            KineticAutoFile a = AUTOS.get(name);
            assertNotNull(name, a);
            assertTrue(a.name + " resets the pose", a.resetPose);
            assertNull(a.name + " starts where its first path starts", a.startingPose);
            assertFalse(a.name + " drives a path", a.pathNames().isEmpty());
        }
    }

    @Test
    public void everyAutoFitsInTheAutoPeriodForBothAlliances() {
        for (KineticAutoFile a : AUTOS.values()) {
            for (String alliance : ALLIANCES) {
                Map<String, KineticPath> paths = new LinkedHashMap<String, KineticPath>();
                Map<String, KineticTrajectory> trajectories = new LinkedHashMap<String, KineticTrajectory>();
                for (String name : a.pathNames()) {
                    KineticPath p = PATHS.get(name);
                    assertNotNull(a.name + " uses the path " + name, p);
                    KineticPath flipped = p.forAlliance(project, alliance);
                    paths.put(name, flipped);
                    trajectories.put(name, trajectory(flipped, a.name + " (" + alliance + ")"));
                }
                KineticAutoPlan plan = new KineticAutoPlan(a, paths, trajectories, project, alliance,
                        Superstructure.COMMANDS);
                String where = a.name + " (" + alliance + ")";
                assertTrue(where + " plan errors: " + plan.errors(), plan.errors().isEmpty());
                assertTrue(where + " plan warnings: " + plan.warnings(), plan.warnings().isEmpty());
                assertTrue(where + " takes " + plan.totalS() + " s", plan.totalS() <= AUTO_PERIOD_S);
                // an auto that only waits or runs a mechanism has no path, so it needs no start pose
                if (!paths.isEmpty()) assertNotNull(where + " has a start pose", plan.startPose());
            }
        }
    }

    @Test
    public void everyPathStaysInsideTheFieldForBothAlliances() {
        double halfL = project.robot.halfLengthIn();
        double halfW = project.robot.halfWidthIn();
        double S = project.fieldSizeIn;
        for (KineticPath p : PATHS.values()) {
            double lo = "ftc".equals(p.frame) ? -S / 2 : 0; // each file has its own coordinate frame
            double hi = lo + S;
            for (String alliance : ALLIANCES) {
                String where = p.name + " (" + alliance + ")";
                KineticTrajectory traj = trajectory(p.forAlliance(project, alliance), where);
                assertTrue(where + " takes " + traj.totalTimeS() + " s", traj.totalTimeS() <= AUTO_PERIOD_S);
                double[] s = new double[KineticTrajectory.STATE_SIZE];
                int steps = (int) Math.ceil(traj.totalTimeS() / 0.02);
                for (int i = 0; i <= steps; i++) {
                    traj.sampleInto(Math.min(traj.totalTimeS(), i * 0.02), s);
                    double r = Math.toRadians(s[KineticTrajectory.ROTATION]);
                    double c = Math.cos(r);
                    double sn = Math.sin(r);
                    for (int corner = 0; corner < 4; corner++) {
                        double fx = (corner & 1) == 0 ? halfL : -halfL;
                        double fy = (corner & 2) == 0 ? halfW : -halfW;
                        double x = s[KineticTrajectory.X] + fx * c - fy * sn;
                        double y = s[KineticTrajectory.Y] + fx * sn + fy * c;
                        assertTrue(where + " leaves the field at t = " + s[KineticTrajectory.TIME] + " s: (" + x
                                + ", " + y + ")", x >= lo - EPS && x <= hi + EPS && y >= lo - EPS && y <= hi + EPS);
                    }
                }
            }
        }
    }

    private static KineticTrajectory trajectory(KineticPath p, String where) {
        String[] error = new String[1];
        KineticTrajectory t = KineticTrajectoryGenerator.tryGenerate(p, project, error);
        assertNotNull(where + ": " + p.name + " cannot be driven: " + error[0], t);
        return t;
    }

    // ------------------------------------------------------------------------------------------------ generic names

    /** A team number: four or five digits standing alone. */
    private static final Pattern NUMBER = Pattern.compile("(?<![\\p{L}\\p{N}.])\\p{N}{4,5}(?![\\p{L}\\p{N}])");
    /** A season pack id: letters, a dash, and a year (the form Kinetic's season fields use), or ftc- and a year. */
    private static final Pattern PACK_ID = Pattern.compile("(?i)(?:\\b[a-z][a-z0-9]*-(?:19|20)\\d{2}\\b|ftc-?\\d{4})");

    @Test
    public void everyAssetFileHasGenericNamesOnly() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        List<File> files = TemplateAssets.allAssets();
        assertTrue("asset files", files.size() >= 6);
        List<String> problems = new ArrayList<String>();
        for (File f : files) {
            String text = TemplateAssets.read(f);
            Matcher pack = PACK_ID.matcher(text);
            while (pack.find()) problems.add(f.getName() + ": " + pack.group());
            if (!f.getName().endsWith(".json") && !f.getName().endsWith(".kpath") && !f.getName().endsWith(".kauto")) {
                continue;
            }
            List<String> strings = new ArrayList<String>();
            strings(TemplateAssets.parse(text), strings);
            for (String s : strings) {
                if (Catalog.motor(s) != null) continue; // a motor catalog id (gobilda-5203-312) holds a part number
                Matcher m = NUMBER.matcher(s);
                while (m.find()) {
                    if (!TemplateAssets.TEMPLATE_TEAM_NUMBER.equals(m.group())) {
                        problems.add(f.getName() + ": a team-number-like " + m.group() + " in \"" + s + "\"");
                    }
                }
            }
        }
        assertTrue("generic names only: " + problems, problems.isEmpty());
    }

    @Test
    public void theOnlyTeamNumberIsThePlaceholderInTheManifest() {
        assumeTrue(TemplateAssets.TEMPLATE_ONLY, TemplateAssets.isUnsetTemplate());
        Pattern token = Pattern.compile("(?<!\\p{N})" + TemplateAssets.TEMPLATE_TEAM_NUMBER + "(?!\\p{N})");
        int placeholders = 0;
        for (File f : TemplateAssets.allAssets()) {
            Matcher m = token.matcher(TemplateAssets.read(f));
            while (m.find()) {
                assertEquals("00000 appears only in the manifest's placeholder list", "kinetic.template.json",
                        f.getName());
                placeholders++;
            }
        }
        assertEquals("the team-number placeholder token", 1, placeholders);
    }

    /** Every string in a parsed JSON value, keys included. */
    @SuppressWarnings("unchecked")
    private static void strings(Object v, List<String> out) {
        if (v instanceof String) {
            out.add((String) v);
        } else if (v instanceof Map) {
            for (Map.Entry<String, Object> e : ((Map<String, Object>) v).entrySet()) {
                out.add(e.getKey());
                strings(e.getValue(), out);
            }
        } else if (v instanceof List) {
            for (Object o : (List<Object>) v) strings(o, out);
        }
    }
}
