package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.bylazar.configurables.annotations.Configurable;

/** 跑打程序和跑打标定程序的参数，都可以在 Panels 上实时改。 */
@Configurable
public class SotmConfig {

    /** 标定表文件名，存在主控的 /sdcard/FIRST/ 下。红蓝共用一张表。 */
    public static String TABLE_FILE = "sotm_shot_table.csv";

    /** 比赛程序用哪种模型：0 = 点间插值，1 = 拟合曲线。标定程序里的"建议值"永远用插值。 */
    public static int MODEL_TYPE = 0;
    /** 拟合阶数（1 = 直线，2 = 二次……），点数不够时自动降阶。 */
    public static int FIT_DEGREE = 2;

    /** 跑打程序开局时跑打是否开启（Y 切换）。 */
    public static boolean SOTM_DEFAULT_ON = true;
    /** 扣扳机时是否必须云台锁定、飞轮到速才送球（X 切换）。 */
    public static boolean REQUIRE_READY_DEFAULT = true;

    /**
     * 起始位姿（红方坐标，蓝方自动镜像）：没有从自动程序接过位姿时用它，Back / 右摇杆按下也复位到这里。
     * 默认场地正中间，车头朝 +y（和 TeleOp Solo 的起点朝向一样）。
     */
    public static double START_X = 70.75;
    public static double START_Y = 70.75;
    public static double START_HEADING_DEG = 90.0;

    /** 飞轮速度安全上限 (ticks/s)。 */
    public static double MAX_VEL = 2500;

    // ---- 标定程序 ----

    /** 标定从哪张表开始：0 = 读文件（没有文件就用代码表），1 = 代码表，2 = 空表。只在 INIT 时读取。 */
    public static int CAL_START_SOURCE = 0;
    public static double CAL_VEL_STEP = 10;
    public static double CAL_HOOD_STEP = 0.01;
    public static double CAL_SCALE_STEP = 0.05;
    /** 新点离旧点不到这个距离 (in) 就替换旧点。 */
    public static double CAL_MERGE_DIST_IN = 1.0;
    /** 底盘速度超过这个值 (in/s) 不允许记录点。 */
    public static double CAL_MAX_RECORD_SPEED = 2.0;
    /** 偏离拟合曲线超过这个值就在点表里标 ⚠，提示可能测错了。 */
    public static double OUTLIER_VEL = 25;
    public static double OUTLIER_HOOD = 0.03;

    private SotmConfig() {
    }
}
