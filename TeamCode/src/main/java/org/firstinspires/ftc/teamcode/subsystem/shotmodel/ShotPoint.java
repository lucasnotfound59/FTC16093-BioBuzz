package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** 一个标定点：在这个距离上，用这组飞轮速度和 Hood 能打进。 */
public final class ShotPoint {
    /** 云台轴心到瞄准点的水平距离 (in)。 */
    public final double distance;
    /** 飞轮速度 (ticks/s)。 */
    public final double velocity;
    /** Hood 舵机位置 (0~1)。 */
    public final double hood;

    public ShotPoint(double distance, double velocity, double hood) {
        this.distance = distance;
        this.velocity = velocity;
        this.hood = hood;
    }

    /** 由代码里的三个并列数组（ShooterSubsystem.SHOT_*）生成点；长度不一致时返回空表。 */
    public static List<ShotPoint> fromArrays(double[] distances, double[] velocities, double[] hoods) {
        if (distances == null || velocities == null || hoods == null
                || distances.length != velocities.length || distances.length != hoods.length) {
            return Collections.emptyList();
        }
        List<ShotPoint> points = new ArrayList<>(distances.length);
        for (int i = 0; i < distances.length; i++) {
            points.add(new ShotPoint(distances[i], velocities[i], hoods[i]));
        }
        return points;
    }

    @Override
    public String toString() {
        return String.format(java.util.Locale.US, "(%.2f in, %.0f, %.3f)", distance, velocity, hood);
    }
}
