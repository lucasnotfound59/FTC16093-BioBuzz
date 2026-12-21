package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Arrays;
import java.util.Locale;

public class ShotTableStoreTest {

    private static final double EPS = 1e-9;

    @Rule
    public TemporaryFolder tmp = new TemporaryFolder();

    @Test
    public void writeThenReadKeepsPointsAndFlightTimeScale() throws IOException {
        File f = new File(tmp.getRoot(), "sub/table.csv");

        ShotTableStore.write(f, Arrays.asList(
                new ShotPoint(23.5, 1570, 0.71),
                new ShotPoint(41.98, 1640.5, 0.4375)), 1.15);
        ShotTableStore.Table t = ShotTableStore.read(f);

        assertEquals(2, t.points.size());
        assertEquals(41.98, t.points.get(1).distance, 1e-6);
        assertEquals(1640.5, t.points.get(1).velocity, 1e-6);
        assertEquals(0.4375, t.points.get(1).hood, 1e-6);
        assertEquals(1.15, t.flightTimeScale, 1e-6);
    }

    @Test
    public void readMissingFileReturnsNull() throws IOException {
        assertNull(ShotTableStore.read(new File(tmp.getRoot(), "nope.csv")));
    }

    @Test
    public void readSkipsCommentsBlankAndBrokenLines() throws IOException {
        File f = tmp.newFile("table.csv");
        FileWriter w = new FileWriter(f);
        w.write("# 注释\n\n30,1600,0.5\nabc,def\n40,1700\n 50 , 1750 , 0.3 \n");
        w.close();

        ShotTableStore.Table t = ShotTableStore.read(f);

        assertEquals(2, t.points.size());
        assertEquals(50, t.points.get(1).distance, EPS);
        assertTrue(Double.isNaN(t.flightTimeScale));
    }

    @Test
    public void fileFormatDoesNotDependOnDeviceLocale() throws IOException {
        Locale saved = Locale.getDefault();
        try {
            Locale.setDefault(Locale.GERMANY);
            File f = new File(tmp.getRoot(), "table.csv");
            ShotTableStore.write(f, Arrays.asList(new ShotPoint(30.25, 1600, 0.5)), 1.0);

            Locale.setDefault(Locale.US);
            ShotTableStore.Table t = ShotTableStore.read(f);

            assertEquals(1, t.points.size());
            assertEquals(30.25, t.points.get(0).distance, 1e-6);
        } finally {
            Locale.setDefault(saved);
        }
    }
}
