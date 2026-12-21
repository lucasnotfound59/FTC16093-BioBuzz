package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotModel;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotPoint;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotTableEditor;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotTableStore;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.io.IOException;
import java.util.List;
import java.util.Locale;

/**
 * 跑打标定程序。两种模式（Y 切换）：
 *
 * <p><b>定点标定</b>（默认，跑打关）：开到一个位置停下，云台自动对准。飞轮速度和 Hood
 * = 模型在当前距离的建议值（点间插值）+ 手动偏移。十字键调偏移，试射，打得准就按 A 记录
 * (距离, 速度, Hood)。离已有点 1 in 以内会替换旧点。记录后偏移清零，模型已经经过这个点，
 * 所以指令不会跳。每次记录/撤销都立刻存到主控文件。
 *
 * <p><b>跑打测试</b>（跑打开）：飞轮和 Hood 完全按比赛程序的模型走。匀速开过 HIVE 前试射，
 * 球落点偏向车运动方向就按十字键右（加大飞行时间比例），偏向反方向就按左。比例也存进文件。
 *
 * <p>按键（gamepad1）：
 * <ul>
 *   <li>左摇杆平移，右摇杆转向，左扳机慢速；右扳机射球，右肩键吸球，左肩键吐球</li>
 *   <li>定点标定：十字键上/下 速度 ±10，右/左 Hood ±0.01；Back 偏移清零</li>
 *   <li>跑打测试：十字键右/左 飞行时间比例 ±0.05</li>
 *   <li>A 记录点，B 撤销上一次记录，Y 切换模式，X 必须就绪才发射开关</li>
 *   <li>左摇杆按下 翻花，右摇杆按下 复位到起点位姿</li>
 * </ul>
 */
public abstract class SotmCalibration extends SotmOpModeBase {

    private ShotTableEditor editor;
    private boolean driveByMode = false;
    private double velOffset = 0.0;
    private double hoodOffset = 0.0;
    private String message = "";
    private String saveStatus = "还没保存";

    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight;
    private boolean lastA, lastB, lastX, lastY, lastBack, lastLsb, lastRsb;

    @Override
    protected int tableStartSource() {
        return SotmConfig.CAL_START_SOURCE;
    }

    @Override
    public void initialize() {
        super.initialize();
        editor = new ShotTableEditor(tablePoints);
    }

    @Override
    public void initLoop() {
        follower.update();
        Pose p = drive.getPose();
        telemetry.addData("联盟", alliance());
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("起始表", "%d 点，%s", model.size(), tableSource);
        telemetry.addData("保存到", tableFile().getPath());
        telemetry.addLine("十字键 上/下 速度，右/左 Hood；A 记录，B 撤销，Y 定点/跑打，X 就绪开关");
        telemetry.addLine("Back 偏移清零，左摇杆按下 翻花，右摇杆按下 复位起点");
        telemetry.update();
    }

    @Override
    public void onStart() {
        drive.startTeleOp();
        FieldConstants.AIM_POINT_INDEX = FieldConstants.aimPointIndexForY(drive.getPose().y());
        aim.enable();
        aim.setShootOnTheMove(false);
        requireReady = SotmConfig.REQUIRE_READY_DEFAULT;
        lastLoopTime = getRuntime();
    }

    @Override
    public void run() {
        double now = getRuntime();
        lastLoopTime = now;

        boolean pressA = gamepad1.a && !lastA;
        boolean pressB = gamepad1.b && !lastB;
        boolean pressUp = gamepad1.dpad_up && !lastDpadUp;
        boolean pressDown = gamepad1.dpad_down && !lastDpadDown;
        boolean pressLeft = gamepad1.dpad_left && !lastDpadLeft;
        boolean pressRight = gamepad1.dpad_right && !lastDpadRight;

        if (gamepad1.y && !lastY) {
            driveByMode = !driveByMode;
            aim.setShootOnTheMove(driveByMode);
            velOffset = 0.0;
            hoodOffset = 0.0;
            message = driveByMode ? "跑打测试：飞轮按模型走，十字键左右调飞行时间比例" : "定点标定";
        }
        if (gamepad1.x && !lastX) {
            requireReady = !requireReady;
        }
        if (gamepad1.left_stick_button && !lastLsb) {
            flower.toggle();
        }
        if (gamepad1.right_stick_button && !lastRsb) {
            drive.setPose(startPose());
            message = "已复位到起点位姿";
        }
        if (gamepad1.back && !lastBack) {
            velOffset = 0.0;
            hoodOffset = 0.0;
            message = "偏移清零";
        }

        if (driveByMode) {
            if (pressRight != pressLeft) {
                double step = pressRight ? SotmConfig.CAL_SCALE_STEP : -SotmConfig.CAL_SCALE_STEP;
                aim.setFlightTimeScale(Math.max(0.0, aim.getFlightTimeScale() + step));
                message = String.format(Locale.US, "飞行时间比例 → %.2f", aim.getFlightTimeScale());
                save();
            }
        } else {
            if (pressUp) {
                velOffset += SotmConfig.CAL_VEL_STEP;
            } else if (pressDown) {
                velOffset -= SotmConfig.CAL_VEL_STEP;
            }
            if (pressRight) {
                hoodOffset += SotmConfig.CAL_HOOD_STEP;
            } else if (pressLeft) {
                hoodOffset -= SotmConfig.CAL_HOOD_STEP;
            }
        }

        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastBack = gamepad1.back;
        lastLsb = gamepad1.left_stick_button;
        lastRsb = gamepad1.right_stick_button;

        driveFromSticks();
        runFeeder(now);
        updateDriveAndAim();

        refreshModelIfConfigChanged();
        double distance = shotDistance();
        double suggestVel = suggestion(true, distance);
        double suggestHood = suggestion(false, distance);
        double cmdVel;
        double cmdHood;
        if (driveByMode) {
            cmdVel = model.velocity(modelType(), distance);
            cmdHood = model.hood(modelType(), distance);
        } else {
            cmdVel = Range.clip(suggestVel + velOffset, 0.0, SotmConfig.MAX_VEL);
            cmdHood = Range.clip(suggestHood + hoodOffset, 0.0, 1.0);
        }
        commandShooter(cmdVel, cmdHood);

        if (pressA) {
            record(distance, cmdVel, cmdHood);
        }
        if (pressB) {
            if (editor.undo()) {
                setTable(editor.points());
                message = "已撤销上一次记录";
                save();
            } else {
                message = "没有可以撤销的记录";
            }
        }

        super.run();
        sendTelemetry(distance, suggestVel, suggestHood, cmdVel, cmdHood);
    }

    /** 定点标定的建议值：点间插值（经过测过的点）；空表时用 ShooterSubsystem 的默认值。 */
    private double suggestion(boolean velocity, double distance) {
        if (model.isEmpty() || Double.isNaN(distance)) {
            return velocity ? ShooterSubsystem.ACCELERATE_VEL : ShooterSubsystem.HOOD_POSITION;
        }
        return velocity
                ? model.velocity(ShotModel.Type.INTERPOLATE, distance)
                : model.hood(ShotModel.Type.INTERPOLATE, distance);
    }

    private void record(double distance, double velocity, double hood) {
        if (driveByMode) {
            message = "跑打测试模式不记录点，按 Y 回到定点标定";
            return;
        }
        if (Double.isNaN(distance)) {
            message = "距离无效，不能记录";
            return;
        }
        double speed = chassisSpeed();
        if (speed > SotmConfig.CAL_MAX_RECORD_SPEED) {
            message = String.format(Locale.US, "底盘还在动 (%.1f in/s)，停稳再记录", speed);
            return;
        }
        ShotPoint point = new ShotPoint(distance, velocity, hood);
        ShotPoint replaced = editor.record(point, SotmConfig.CAL_MERGE_DIST_IN);
        setTable(editor.points());
        velOffset = 0.0;
        hoodOffset = 0.0;
        message = replaced == null
                ? "已记录 " + point
                : "已记录 " + point + "，替换了 " + replaced;
        save();
    }

    private void save() {
        try {
            ShotTableStore.write(tableFile(), editor.points(), aim.getFlightTimeScale());
            saveStatus = String.format(Locale.US, "已保存 %d 点（%.0f s）", editor.points().size(), getRuntime());
            RobotLog.i("SOTM calibration saved:\n" + model.toJavaArrays()
                    + String.format(Locale.US, "\nflight_time_scale=%.3f", aim.getFlightTimeScale()));
        } catch (IOException e) {
            saveStatus = "保存失败：" + e.getMessage();
            RobotLog.e("SOTM calibration save failed: " + e);
        }
    }

    private void sendTelemetry(double distance, double suggestVel, double suggestHood,
                               double cmdVel, double cmdHood) {
        out.addData("模式", driveByMode ? "跑打测试（Y 切回定点标定）" : "定点标定（Y 切到跑打测试）");
        out.addData("距离", "%.1f in   底盘 %.1f in/s", distance, chassisSpeed());
        out.addData("建议值", "插值 %.0f / %.3f   拟合 %.0f / %.3f",
                suggestVel, suggestHood,
                model.velocity(ShotModel.Type.FIT, distance), model.hood(ShotModel.Type.FIT, distance));
        out.addData("当前指令", "%.0f / %.3f   偏移 %+.0f / %+.3f", cmdVel, cmdHood, velOffset, hoodOffset);
        addCommonTelemetry();
        out.addData("提示", message);
        out.addData("文件", saveStatus);

        List<ShotPoint> pts = model.points();
        boolean residualsMeaningful = pts.size() > model.effectiveFitDegree() + 1;
        out.addLine(String.format(Locale.US, "---- 点表（%d 点，拟合 %d 阶；残差 = 测量 - 拟合）----",
                pts.size(), model.effectiveFitDegree()));
        for (int i = 0; i < pts.size(); i++) {
            ShotPoint p = pts.get(i);
            String residual = "";
            if (residualsMeaningful) {
                double rv = model.velocityResidual(i);
                double rh = model.hoodResidual(i);
                boolean outlier = Math.abs(rv) > SotmConfig.OUTLIER_VEL || Math.abs(rh) > SotmConfig.OUTLIER_HOOD;
                residual = String.format(Locale.US, "  残差 %+.0f / %+.3f%s", rv, rh, outlier ? "  ⚠" : "");
            }
            out.addLine(String.format(Locale.US, "%2d  %6.2f in  %5.0f  %.3f%s",
                    i + 1, p.distance, p.velocity, p.hood, residual));
        }
        out.addLine("---- 粘贴到 ShooterSubsystem（可选，文件已自动生效）----");
        out.addLine(model.toJavaArrays());
        out.update();
    }
}
