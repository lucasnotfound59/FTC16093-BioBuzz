package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class ShotModelTest {

    private static final double EPS = 1e-6;

    private static ShotModel model(int fitDegree, ShotPoint... points) {
        return new ShotModel(Arrays.asList(points), fitDegree);
    }

    @Test
    public void interpolationBlendsNeighbouringPoints() {
        ShotModel m = model(2, new ShotPoint(20, 1500, 0.6), new ShotPoint(40, 1700, 0.4));

        assertEquals(1600, m.velocity(ShotModel.Type.INTERPOLATE, 30), EPS);
        assertEquals(0.5, m.hood(ShotModel.Type.INTERPOLATE, 30), EPS);
    }

    @Test
    public void interpolationHoldsEndpointsOutsideMeasuredRange() {
        ShotModel m = model(2, new ShotPoint(20, 1500, 0.6), new ShotPoint(40, 1700, 0.4));

        assertEquals(1500, m.velocity(ShotModel.Type.INTERPOLATE, 5), EPS);
        assertEquals(0.4, m.hood(ShotModel.Type.INTERPOLATE, 90), EPS);
    }

    @Test
    public void pointsAreSortedByDistance() {
        ShotModel m = model(2,
                new ShotPoint(40, 1700, 0.4),
                new ShotPoint(20, 1500, 0.6),
                new ShotPoint(30, 1550, 0.5));

        List<ShotPoint> pts = m.points();
        assertEquals(20, pts.get(0).distance, EPS);
        assertEquals(30, pts.get(1).distance, EPS);
        assertEquals(40, pts.get(2).distance, EPS);
        assertEquals(1525, m.velocity(ShotModel.Type.INTERPOLATE, 25), EPS);
    }

    @Test
    public void linearFitReproducesExactLine() {
        // v = 1000 + 10 d, hood = 1 - 0.01 d
        ShotModel m = model(1,
                new ShotPoint(20, 1200, 0.8),
                new ShotPoint(30, 1300, 0.7),
                new ShotPoint(50, 1500, 0.5));

        assertEquals(1400, m.velocity(ShotModel.Type.FIT, 40), 1e-6);
        assertEquals(0.6, m.hood(ShotModel.Type.FIT, 40), 1e-9);
    }

    @Test
    public void quadraticFitReproducesExactParabola() {
        // v = 1500 + 0.1 (d - 40)^2, hood = 0.3 + 0.0005 d^2 / 10
        double[] ds = {20, 28, 35, 41, 47, 60};
        ShotPoint[] pts = new ShotPoint[ds.length];
        for (int i = 0; i < ds.length; i++) {
            double d = ds[i];
            pts[i] = new ShotPoint(d, 1500 + 0.1 * (d - 40) * (d - 40), 0.3 + 0.00005 * d * d);
        }
        ShotModel m = model(2, pts);

        assertEquals(1500 + 0.1 * 13 * 13, m.velocity(ShotModel.Type.FIT, 53), 1e-6);
        assertEquals(0.3 + 0.00005 * 53 * 53, m.hood(ShotModel.Type.FIT, 53), 1e-9);
    }

    @Test
    public void fitLowersDegreeWhenTooFewPoints() {
        // 两个点只能拟合直线
        ShotModel m = model(2, new ShotPoint(20, 1500, 0.6), new ShotPoint(40, 1700, 0.4));

        assertEquals(1600, m.velocity(ShotModel.Type.FIT, 30), 1e-6);
        assertEquals(1, m.effectiveFitDegree());
    }

    @Test
    public void fitDoesNotExtrapolateBeyondMeasuredRange() {
        ShotModel m = model(1, new ShotPoint(20, 1500, 0.6), new ShotPoint(40, 1700, 0.4));

        assertEquals(1500, m.velocity(ShotModel.Type.FIT, 0), 1e-6);
        assertEquals(1700, m.velocity(ShotModel.Type.FIT, 100), 1e-6);
    }

    @Test
    public void emptyModelReturnsNaN() {
        ShotModel m = new ShotModel(Collections.<ShotPoint>emptyList(), 2);

        assertTrue(Double.isNaN(m.velocity(ShotModel.Type.INTERPOLATE, 30)));
        assertTrue(Double.isNaN(m.hood(ShotModel.Type.FIT, 30)));
        assertTrue(m.isEmpty());
    }

    @Test
    public void singlePointIsConstantForBothTypes() {
        ShotModel m = model(2, new ShotPoint(30, 1600, 0.5));

        assertEquals(1600, m.velocity(ShotModel.Type.INTERPOLATE, 10), EPS);
        assertEquals(1600, m.velocity(ShotModel.Type.FIT, 50), EPS);
        assertEquals(0.5, m.hood(ShotModel.Type.FIT, 50), EPS);
    }

    @Test
    public void repeatedDistanceDoesNotBreakInterpolation() {
        ShotModel m = model(2,
                new ShotPoint(20, 1500, 0.6),
                new ShotPoint(30, 1550, 0.5),
                new ShotPoint(30, 1560, 0.5),
                new ShotPoint(40, 1700, 0.4));

        double v = m.velocity(ShotModel.Type.INTERPOLATE, 30);
        assertTrue(v >= 1550 && v <= 1560);
        assertEquals(1630, m.velocity(ShotModel.Type.INTERPOLATE, 35), EPS);
    }

    @Test
    public void residualIsMeasuredMinusFit() {
        // 三点在一条直线上，第四点比直线高 30
        ShotModel m = model(1,
                new ShotPoint(20, 1500, 0.6),
                new ShotPoint(30, 1600, 0.5),
                new ShotPoint(40, 1700, 0.4),
                new ShotPoint(50, 1830, 0.3));

        double r3 = m.velocityResidual(3);
        double r0 = m.velocityResidual(0);
        assertTrue(r3 > 0);
        assertTrue(r0 > 0);
        assertTrue(Math.abs(m.hoodResidual(2)) < 1e-9);
    }

    @Test
    public void invalidDistanceGivesNaN() {
        ShotModel m = model(2, new ShotPoint(20, 1500, 0.6), new ShotPoint(40, 1700, 0.4));

        assertTrue(Double.isNaN(m.velocity(ShotModel.Type.INTERPOLATE, Double.NaN)));
        assertTrue(Double.isNaN(m.hood(ShotModel.Type.INTERPOLATE, Double.NaN)));
        assertTrue(Double.isNaN(m.velocity(ShotModel.Type.FIT, Double.NaN)));
    }

    @Test
    public void fromArraysBuildsPointsAndRejectsMismatchedLengths() {
        List<ShotPoint> pts = ShotPoint.fromArrays(
                new double[]{20, 40}, new double[]{1500, 1700}, new double[]{0.6, 0.4});
        assertEquals(2, pts.size());
        assertEquals(1700, pts.get(1).velocity, EPS);

        assertTrue(ShotPoint.fromArrays(new double[]{20, 40}, new double[]{1500}, new double[]{0.6, 0.4}).isEmpty());
        assertTrue(ShotPoint.fromArrays(null, null, null).isEmpty());
    }

    @Test
    public void javaArraysTextCanBePastedIntoShooterSubsystem() {
        ShotModel m = model(2, new ShotPoint(40, 1700, 0.4), new ShotPoint(20, 1500, 0.625));

        String text = m.toJavaArrays();
        assertTrue(text, text.contains("SHOT_DIST_IN = {20.00, 40.00};"));
        assertTrue(text, text.contains("SHOT_VEL = {1500, 1700};"));
        assertTrue(text, text.contains("SHOT_HOOD = {0.625, 0.400};"));
    }
}
