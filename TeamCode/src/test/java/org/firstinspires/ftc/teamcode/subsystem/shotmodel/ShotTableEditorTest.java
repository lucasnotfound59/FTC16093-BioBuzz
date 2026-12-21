package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class ShotTableEditorTest {

    private static final double EPS = 1e-9;

    @Test
    public void recordAddsNewPoint() {
        ShotTableEditor e = new ShotTableEditor(Collections.<ShotPoint>emptyList());

        ShotPoint replaced = e.record(new ShotPoint(30, 1600, 0.5), 1.0);

        assertNull(replaced);
        assertEquals(1, e.points().size());
    }

    @Test
    public void recordReplacesNearestPointWithinMergeDistance() {
        ShotPoint old = new ShotPoint(30, 1600, 0.5);
        ShotTableEditor e = new ShotTableEditor(Arrays.asList(new ShotPoint(20, 1500, 0.6), old));

        ShotPoint replaced = e.record(new ShotPoint(30.6, 1620, 0.48), 1.0);

        assertSame(old, replaced);
        List<ShotPoint> pts = e.points();
        assertEquals(2, pts.size());
        assertEquals(30.6, pts.get(1).distance, EPS);
        assertEquals(1620, pts.get(1).velocity, EPS);
    }

    @Test
    public void recordKeepsPointsOutsideMergeDistance() {
        ShotTableEditor e = new ShotTableEditor(Arrays.asList(new ShotPoint(30, 1600, 0.5)));

        e.record(new ShotPoint(31.5, 1620, 0.48), 1.0);

        assertEquals(2, e.points().size());
    }

    @Test
    public void undoRevertsAddAndReplace() {
        ShotTableEditor e = new ShotTableEditor(Arrays.asList(new ShotPoint(30, 1600, 0.5)));
        e.record(new ShotPoint(40, 1700, 0.4), 1.0);
        e.record(new ShotPoint(30.2, 1650, 0.45), 1.0);

        assertTrue(e.undo());
        assertEquals(1600, e.points().get(0).velocity, EPS);
        assertEquals(2, e.points().size());

        assertTrue(e.undo());
        assertEquals(1, e.points().size());

        assertFalse(e.undo());
    }

    @Test
    public void pointsAreReturnedSortedByDistance() {
        ShotTableEditor e = new ShotTableEditor(Collections.<ShotPoint>emptyList());
        e.record(new ShotPoint(50, 1700, 0.3), 1.0);
        e.record(new ShotPoint(20, 1500, 0.6), 1.0);

        assertEquals(20, e.points().get(0).distance, EPS);
    }
}
