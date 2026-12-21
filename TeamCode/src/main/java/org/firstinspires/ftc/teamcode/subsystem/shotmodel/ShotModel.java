package org.firstinspires.ftc.teamcode.subsystem.shotmodel;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

/**
 * 距离 → (飞轮速度, Hood) 模型。两种算法，比赛时用哪种由 {@link Type} 决定：
 * <ul>
 *   <li>{@link Type#INTERPOLATE} 点间插值：测过的点原样复现，两点之间线性混合，超出范围取端点。</li>
 *   <li>{@link Type#FIT} 拟合曲线：速度和 Hood 各做一条最小二乘多项式，平滑测量误差；
 *       只在测过的距离范围内取值，不外推。点数不够时自动降阶。</li>
 * </ul>
 * 纯 Java，不依赖硬件，方便单元测试。
 */
public final class ShotModel {

    public enum Type {
        INTERPOLATE,
        FIT
    }

    public static final int MAX_FIT_DEGREE = 4;

    private final List<ShotPoint> points;
    private final double[] ds;
    private final double[] vs;
    private final double[] hs;
    private final Polynomial velocityFit;
    private final Polynomial hoodFit;

    public ShotModel(List<ShotPoint> points, int fitDegree) {
        List<ShotPoint> sorted = new ArrayList<>(points);
        // 稳定排序：距离相同的点保持原先顺序
        Collections.sort(sorted, new Comparator<ShotPoint>() {
            @Override
            public int compare(ShotPoint a, ShotPoint b) {
                return Double.compare(a.distance, b.distance);
            }
        });
        this.points = Collections.unmodifiableList(sorted);

        int n = sorted.size();
        ds = new double[n];
        vs = new double[n];
        hs = new double[n];
        for (int i = 0; i < n; i++) {
            ds[i] = sorted.get(i).distance;
            vs[i] = sorted.get(i).velocity;
            hs[i] = sorted.get(i).hood;
        }

        int degree = Math.max(0, Math.min(fitDegree, MAX_FIT_DEGREE));
        degree = Math.min(degree, Math.max(0, distinctCount(ds) - 1));
        velocityFit = n == 0 ? null : Polynomial.fit(ds, vs, degree);
        hoodFit = n == 0 ? null : Polynomial.fit(ds, hs, degree);
    }

    public List<ShotPoint> points() {
        return points;
    }

    public int size() {
        return points.size();
    }

    public boolean isEmpty() {
        return points.isEmpty();
    }

    public double minDistance() {
        return isEmpty() ? Double.NaN : ds[0];
    }

    public double maxDistance() {
        return isEmpty() ? Double.NaN : ds[ds.length - 1];
    }

    /** 实际用的拟合阶数（点数不够或数据退化时会低于设定值）。空模型返回 -1。 */
    public int effectiveFitDegree() {
        return velocityFit == null ? -1 : velocityFit.degree();
    }

    public double velocity(Type type, double distance) {
        return type == Type.FIT ? evalFit(velocityFit, distance) : interpolate(vs, distance);
    }

    public double hood(Type type, double distance) {
        return type == Type.FIT ? evalFit(hoodFit, distance) : interpolate(hs, distance);
    }

    /** 第 i 个点（按距离排序）的速度减拟合值。正数 = 这个点比曲线高。 */
    public double velocityResidual(int i) {
        return vs[i] - evalFit(velocityFit, ds[i]);
    }

    /** 第 i 个点（按距离排序）的 Hood 减拟合值。 */
    public double hoodResidual(int i) {
        return hs[i] - evalFit(hoodFit, ds[i]);
    }

    /** 生成可以直接粘贴进 ShooterSubsystem 的三行数组。 */
    public String toJavaArrays() {
        StringBuilder d = new StringBuilder("SHOT_DIST_IN = {");
        StringBuilder v = new StringBuilder("SHOT_VEL = {");
        StringBuilder h = new StringBuilder("SHOT_HOOD = {");
        for (int i = 0; i < ds.length; i++) {
            String sep = i == 0 ? "" : ", ";
            d.append(sep).append(String.format(Locale.US, "%.2f", ds[i]));
            v.append(sep).append(String.format(Locale.US, "%.0f", vs[i]));
            h.append(sep).append(String.format(Locale.US, "%.3f", hs[i]));
        }
        return d.append("};\n").append(v).append("};\n").append(h).append("};").toString();
    }

    private double evalFit(Polynomial fit, double distance) {
        if (fit == null) {
            return Double.NaN;
        }
        return fit.eval(clamp(distance, ds[0], ds[ds.length - 1]));
    }

    private double interpolate(double[] ys, double x) {
        int n = ds.length;
        if (n == 0 || Double.isNaN(x)) {
            return Double.NaN;
        }
        if (x <= ds[0]) {
            return ys[0];
        }
        int last = n - 1;
        if (x >= ds[last]) {
            return ys[last];
        }
        for (int i = 0; i < last; i++) {
            if (x <= ds[i + 1]) {
                double span = ds[i + 1] - ds[i];
                if (span <= 0.0) {
                    return ys[i + 1];
                }
                return ys[i] + (x - ds[i]) / span * (ys[i + 1] - ys[i]);
            }
        }
        return ys[last];
    }

    private static int distinctCount(double[] sortedXs) {
        int count = 0;
        for (int i = 0; i < sortedXs.length; i++) {
            if (i == 0 || sortedXs[i] != sortedXs[i - 1]) {
                count++;
            }
        }
        return count;
    }

    private static double clamp(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }

    /** 最小二乘多项式。x 先平移缩放到 [-1, 1] 附近再拟合，避免高次项数值不稳定。 */
    static final class Polynomial {
        private final double[] coeffs;
        private final double center;
        private final double scale;

        private Polynomial(double[] coeffs, double center, double scale) {
            this.coeffs = coeffs;
            this.center = center;
            this.scale = scale;
        }

        int degree() {
            return coeffs.length - 1;
        }

        double eval(double x) {
            double u = (x - center) / scale;
            double y = 0.0;
            for (int k = coeffs.length - 1; k >= 0; k--) {
                y = y * u + coeffs[k];
            }
            return y;
        }

        /** 从 degree 开始拟合，方程奇异就降一阶，直到常数。 */
        static Polynomial fit(double[] xs, double[] ys, int degree) {
            double min = xs[0];
            double max = xs[0];
            for (double x : xs) {
                min = Math.min(min, x);
                max = Math.max(max, x);
            }
            double center = 0.5 * (min + max);
            double scale = max > min ? 0.5 * (max - min) : 1.0;

            for (int d = degree; d >= 0; d--) {
                double[] c = solveLeastSquares(xs, ys, d, center, scale);
                if (c != null) {
                    return new Polynomial(c, center, scale);
                }
            }
            return new Polynomial(new double[]{ys[0]}, center, scale);
        }

        private static double[] solveLeastSquares(
                double[] xs, double[] ys, int degree, double center, double scale) {
            int m = degree + 1;
            double[][] a = new double[m][m + 1];
            for (int i = 0; i < xs.length; i++) {
                double u = (xs[i] - center) / scale;
                double[] pow = new double[2 * m - 1];
                pow[0] = 1.0;
                for (int k = 1; k < pow.length; k++) {
                    pow[k] = pow[k - 1] * u;
                }
                for (int r = 0; r < m; r++) {
                    for (int c = 0; c < m; c++) {
                        a[r][c] += pow[r + c];
                    }
                    a[r][m] += pow[r] * ys[i];
                }
            }
            return gaussSolve(a, m);
        }

        /** 带部分主元的高斯消元，奇异时返回 null。 */
        private static double[] gaussSolve(double[][] a, int m) {
            for (int col = 0; col < m; col++) {
                int pivot = col;
                for (int r = col + 1; r < m; r++) {
                    if (Math.abs(a[r][col]) > Math.abs(a[pivot][col])) {
                        pivot = r;
                    }
                }
                if (Math.abs(a[pivot][col]) < 1e-10) {
                    return null;
                }
                double[] tmp = a[col];
                a[col] = a[pivot];
                a[pivot] = tmp;
                for (int r = col + 1; r < m; r++) {
                    double f = a[r][col] / a[col][col];
                    for (int c = col; c <= m; c++) {
                        a[r][c] -= f * a[col][c];
                    }
                }
            }
            double[] x = new double[m];
            for (int r = m - 1; r >= 0; r--) {
                double s = a[r][m];
                for (int c = r + 1; c < m; c++) {
                    s -= a[r][c] * x[c];
                }
                x[r] = s / a[r][r];
            }
            return x;
        }
    }
}
