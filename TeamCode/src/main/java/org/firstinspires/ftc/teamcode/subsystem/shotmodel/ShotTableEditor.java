package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Deque;
import java.util.List;

/** 标定时编辑点表：记录新点（离旧点太近就替换旧点）和撤销。 */
public final class ShotTableEditor {

    private List<ShotPoint> points;
    private final Deque<List<ShotPoint>> history = new ArrayDeque<>();

    public ShotTableEditor(List<ShotPoint> initial) {
        points = sorted(initial);
    }

    /** 按距离排序的当前点表（只读副本）。 */
    public List<ShotPoint> points() {
        return Collections.unmodifiableList(points);
    }

    /**
     * 记录一个点。已有点里离它最近、且距离差不超过 mergeDistance 的那个会被替换（重测优先用新数据）。
     *
     * @return 被替换掉的旧点；没有替换时返回 null。
     */
    public ShotPoint record(ShotPoint point, double mergeDistance) {
        history.push(points);
        List<ShotPoint> next = new ArrayList<>(points);
        int nearest = -1;
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < next.size(); i++) {
            double gap = Math.abs(next.get(i).distance - point.distance);
            if (gap <= mergeDistance && gap < best) {
                best = gap;
                nearest = i;
            }
        }
        ShotPoint replaced = nearest >= 0 ? next.remove(nearest) : null;
        next.add(point);
        points = sorted(next);
        return replaced;
    }

    /** 撤销上一次记录。没有可撤销的操作时返回 false。 */
    public boolean undo() {
        if (history.isEmpty()) {
            return false;
        }
        points = history.pop();
        return true;
    }

    private static List<ShotPoint> sorted(List<ShotPoint> in) {
        List<ShotPoint> out = new ArrayList<>(in);
        Collections.sort(out, new Comparator<ShotPoint>() {
            @Override
            public int compare(ShotPoint a, ShotPoint b) {
                return Double.compare(a.distance, b.distance);
            }
        });
        return out;
    }
}
