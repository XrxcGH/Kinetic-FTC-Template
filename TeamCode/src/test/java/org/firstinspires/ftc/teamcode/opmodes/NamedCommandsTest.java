// SPDX-License-Identifier: Apache-2.0
package org.firstinspires.ftc.teamcode.opmodes;

import com.kinetic.auto.KineticAutoFile;
import com.kinetic.auto.KineticCommandNode;
import com.kinetic.auto.KineticNamedCommands;
import com.kinetic.auto.KineticPath;
import com.kinetic.auto.KineticProject;

import org.firstinspires.ftc.teamcode.Superstructure;
import org.firstinspires.ftc.teamcode.TemplateAssets;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.File;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/**
 * The named commands the Auto Builder files use are the ones the Superstructure registers (the Auto OpMode registers
 * them through {@code Superstructure.registerNamedCommands()}): every command an auto, a path's event marker, or the
 * project file names is registered, and every Superstructure command is listed in kinetic.project.json, so the Auto
 * Builder offers it.
 */
public class NamedCommandsTest {
    private Set<String> registered;

    @Before
    public void registerTheSuperstructure() {
        KineticNamedCommands.clear();
        // With no mechanisms enabled, as the template ships: every command is registered and is a logged no-op.
        new Superstructure(null, null, null, null, null, null).registerNamedCommands();
        registered = new LinkedHashSet<String>(Arrays.asList(KineticNamedCommands.names()));
    }

    @After
    public void clear() {
        KineticNamedCommands.clear();
    }

    @Test
    public void theSuperstructureRegistersItsCommands() {
        assertEquals(new LinkedHashSet<String>(Arrays.asList(Superstructure.COMMANDS)), registered);
    }

    @Test
    public void theProjectListsExactlyTheSuperstructureCommands() {
        String text = TemplateAssets.read(TemplateAssets.asset("kinetic.project.json"));
        KineticProject project = KineticProject.parse(text);
        Set<String> listed = project.namedCommands.keySet();
        for (String name : listed) {
            assertTrue("the project lists " + name + ", which is registered", registered.contains(name));
        }
        for (String name : Superstructure.COMMANDS) assertTrue("the project lists " + name, listed.contains(name));
        for (String name : listed) {
            String description = project.namedCommands.get(name).description;
            assertTrue(name + " has a description", description != null && !description.trim().isEmpty());
        }
    }

    @Test
    public void everyCommandTheAutosUseIsRegistered() {
        List<File> autos = TemplateAssets.assets("autos", ".kauto");
        Set<String> used = new LinkedHashSet<String>();
        for (File f : autos) {
            KineticAutoFile a = KineticAutoFile.parse(TemplateAssets.read(f), TemplateAssets.baseName(f), null);
            named(a.command, used);
        }
        // a team's autos may only drive
        if (TemplateAssets.isUnsetTemplate()) {
            assertFalse("the example autos call a named command" + TemplateAssets.SET_NUMBER, used.isEmpty());
        }
        for (String name : used) {
            assertTrue("an auto calls " + name + ", which is registered", registered.contains(name));
        }
    }

    @Test
    public void everyCommandThePathMarkersUseIsRegistered() {
        Set<String> used = new LinkedHashSet<String>();
        for (File f : TemplateAssets.assets("paths", ".kpath")) {
            KineticPath p = KineticPath.parse(TemplateAssets.read(f), TemplateAssets.baseName(f), null);
            for (KineticPath.EventMarker m : p.eventMarkers) {
                // A marker with no command runs the named command of its own name (KineticAuto).
                if (m.command == null) used.add(m.name);
                else named(m.command, used);
            }
        }
        List<String> unknown = new ArrayList<String>();
        for (String name : used) if (!registered.contains(name)) unknown.add(name);
        assertTrue("path markers name commands nobody registers: " + unknown, unknown.isEmpty());
    }

    private static void named(KineticCommandNode n, Set<String> out) {
        if (KineticCommandNode.NAMED.equals(n.type)) out.add(n.name);
        for (KineticCommandNode c : n.children) named(c, out);
    }
}
