package org.firstinspires.ftc.teamcode.subsystem.autoaim;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretAimCalculatorTest {

    private static final double[] DIST = {0, 200};
    private static final double[] TIME = {0.5, 0.5};

    @Test
    public void leadUsesTableFlightTimeByDefault() {
        TurretAimCalculator.ShotSolution s = TurretAimCalculator.solveMovingShot(
                0, 0, 0, 10, 100, 0, DIST, TIME, 3);

        assertEquals(-5.0, s.virtualY, 1e-9);
        assertEquals(0.5, s.flightTime, 1e-9);
    }

    @Test
    public void flightTimeScaleStretchesTheLead() {
        TurretAimCalculator.ShotSolution s = TurretAimCalculator.solveMovingShot(
                0, 0, 0, 10, 100, 0, DIST, TIME, 3, 2.0);

        assertEquals(-10.0, s.virtualY, 1e-9);
        assertEquals(1.0, s.flightTime, 1e-9);
    }
}
