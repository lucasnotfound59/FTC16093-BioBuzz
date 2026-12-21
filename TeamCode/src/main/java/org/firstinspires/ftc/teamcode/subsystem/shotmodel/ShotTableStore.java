package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * 把标定点表存成主控上的 CSV 文件，比赛程序启动时读回来。
 *
 * <pre>
 * # 注释
 * flight_time_scale,1.000
 * 23.00,1570.0,0.7100      ← 距离 (in), 飞轮速度 (ticks/s), Hood
 * </pre>
 * 写文件时先写临时文件再改名，断电也不会留下半个文件。数字一律用 Locale.US 格式。
 */
public final class ShotTableStore {

    public static final String SCALE_KEY = "flight_time_scale";

    /** 读到的内容。flightTimeScale 在文件里没有时为 NaN。 */
    public static final class Table {
        public final List<ShotPoint> points;
        public final double flightTimeScale;

        Table(List<ShotPoint> points, double flightTimeScale) {
            this.points = points;
            this.flightTimeScale = flightTimeScale;
        }
    }

    private ShotTableStore() {
    }

    /** 文件不存在时返回 null。格式不对的行直接跳过。 */
    public static Table read(File file) throws IOException {
        if (!file.isFile()) {
            return null;
        }
        List<ShotPoint> points = new ArrayList<>();
        double scale = Double.NaN;
        try (BufferedReader r = new BufferedReader(
                new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8))) {
            String line;
            while ((line = r.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty() || line.startsWith("#")) {
                    continue;
                }
                String[] cols = line.split(",");
                if (cols.length == 2 && cols[0].trim().equals(SCALE_KEY)) {
                    Double s = parse(cols[1]);
                    if (s != null) {
                        scale = s;
                    }
                    continue;
                }
                if (cols.length != 3) {
                    continue;
                }
                Double d = parse(cols[0]);
                Double v = parse(cols[1]);
                Double h = parse(cols[2]);
                if (d != null && v != null && h != null) {
                    points.add(new ShotPoint(d, v, h));
                }
            }
        }
        return new Table(points, scale);
    }

    public static void write(File file, List<ShotPoint> points, double flightTimeScale) throws IOException {
        File dir = file.getAbsoluteFile().getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            throw new IOException("无法创建目录 " + dir);
        }
        File tmp = new File(file.getPath() + ".tmp");
        try (Writer w = new OutputStreamWriter(new FileOutputStream(tmp), StandardCharsets.UTF_8)) {
            w.write("# BioBuzz 跑打标定表：距离(in),飞轮速度(ticks/s),Hood\n");
            if (Double.isFinite(flightTimeScale)) {
                w.write(String.format(Locale.US, "%s,%.3f%n", SCALE_KEY, flightTimeScale));
            }
            for (ShotPoint p : points) {
                w.write(String.format(Locale.US, "%.2f,%.1f,%.4f%n", p.distance, p.velocity, p.hood));
            }
        }
        if (file.exists() && !file.delete()) {
            throw new IOException("无法覆盖 " + file);
        }
        if (!tmp.renameTo(file)) {
            throw new IOException("无法改名 " + tmp + " -> " + file);
        }
    }

    private static Double parse(String s) {
        try {
            double v = Double.parseDouble(s.trim());
            return Double.isFinite(v) ? v : null;
        } catch (NumberFormatException e) {
            return null;
        }
    }
}
