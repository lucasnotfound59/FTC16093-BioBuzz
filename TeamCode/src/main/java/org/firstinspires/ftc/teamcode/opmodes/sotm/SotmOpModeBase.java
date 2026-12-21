package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.opmodes.CommandOpModeEx;
import org.firstinspires.ftc.teamcode.opmodes.teleop.TeleOpSolo;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.GateSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.PPDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.TransferSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimConfig;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.autoaim.TurretAimCalculator;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotModel;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotPoint;
import org.firstinspires.ftc.teamcode.subsystem.shotmodel.ShotTableStore;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * 跑打比赛程序和跑打标定程序的公共部分：硬件初始化、开车、送球、红蓝瞄准点、读写标定表。
 *
 * <p>红蓝只差瞄准点和复位位姿：蓝方 = 红方镜像（{@link Alliance#fromRed}）。
 * 起点用 {@link SotmConfig#START_X} 等（默认场地正中间），两个靠墙复位点沿用 TeleOp Solo 里的参数。
 */
public abstract class SotmOpModeBase extends CommandOpModeEx {

    protected Telemetry out;
    protected Follower follower;
    protected PPDriveSubsystem drive;
    protected AutoAimSubsystem aim;
    protected ShooterSubsystem shooter;
    protected TransferSubsystem transfer;
    protected GateSubsystem gate;
    protected FlowerSubsystem flower;

    protected List<ShotPoint> tablePoints = new ArrayList<>();
    protected ShotModel model = new ShotModel(Collections.<ShotPoint>emptyList(), 2);
    protected String tableSource = "";
    private int builtFitDegree = -1;

    protected boolean requireReady = SotmConfig.REQUIRE_READY_DEFAULT;
    protected double lastLoopTime;
    private double gateOpenTime = Double.NaN;

    /** 子类决定红方还是蓝方。 */
    protected abstract Alliance alliance();

    /** 标定表从哪里来，见 {@link SotmConfig#CAL_START_SOURCE}。比赛程序固定用 0。 */
    protected abstract int tableStartSource();

    @Override
    public void initialize() {
        Alliance.set(alliance());
        out = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        drive = new PPDriveSubsystem(follower, out);
        drive.setRobotCentric(true);
        boolean poseRestored = drive.restorePose();
        if (!poseRestored) {
            drive.setPose(startPose());
        }

        shooter = new ShooterSubsystem(hardwareMap);
        transfer = new TransferSubsystem(hardwareMap);
        gate = new GateSubsystem(hardwareMap);
        flower = new FlowerSubsystem(hardwareMap);
        shooter.stop();
        transfer.stop();
        gate.stop();
        flower.retract();
        register(shooter, transfer, gate, flower);

        aim = new AutoAimSubsystem(hardwareMap, out, drive::getPose, drive::getVelocity, !poseRestored);
        aim.setAimPointSupplier(this::aimPoint);

        loadTable(tableStartSource());
    }

    @Override
    public void functionalButtons() {
    }

    @Override
    public void end() {
        if (aim != null) {
            aim.disable();
        }
        if (drive != null) {
            drive.stop();
        }
    }

    // ---------------- 红蓝 ----------------

    /** 当前联盟的瞄准点：红方直接用 FieldConstants，蓝方取镜像。上下两个 CELL 仍按机器人 y 自动切换。 */
    protected Pose aimPoint() {
        return alliance().fromRed(FieldConstants.getAimPose());
    }

    protected Pose startPose() {
        return alliance().fromRed(new Pose(SotmConfig.START_X, SotmConfig.START_Y,
                Math.toRadians(SotmConfig.START_HEADING_DEG)));
    }

    protected Pose resetPose() {
        return alliance().fromRed(new Pose(TeleOpSolo.RESET_X, TeleOpSolo.RESET_Y,
                Math.toRadians(TeleOpSolo.RESET_HEADING_DEG)));
    }

    protected Pose resetDownPose() {
        return alliance().fromRed(new Pose(TeleOpSolo.RESET_DOWN_X, TeleOpSolo.RESET_DOWN_Y,
                Math.toRadians(TeleOpSolo.RESET_DOWN_HEADING_DEG)));
    }

    // ---------------- 标定表 / 模型 ----------------

    protected static File tableFile() {
        return new File(AppUtil.FIRST_FOLDER, SotmConfig.TABLE_FILE);
    }

    /** 0 = 读文件（没有就用代码表），1 = 代码表，2 = 空表。文件里的飞行时间比例也一起读进来。 */
    protected void loadTable(int source) {
        List<ShotPoint> points = null;
        double scale = Double.NaN;
        String note = "";
        if (source == 0) {
            try {
                ShotTableStore.Table t = ShotTableStore.read(tableFile());
                if (t == null) {
                    note = "（没有标定文件）";
                } else {
                    if (!t.points.isEmpty()) {
                        points = t.points;
                        tableSource = "文件 " + tableFile().getPath();
                    } else {
                        note = "（标定文件里没有点）";
                    }
                    scale = t.flightTimeScale;
                }
            } catch (IOException e) {
                note = "（读文件失败：" + e.getMessage() + "）";
            }
        }
        if (points == null && source != 2) {
            points = ShotPoint.fromArrays(ShooterSubsystem.SHOT_DIST_IN,
                    ShooterSubsystem.SHOT_VEL, ShooterSubsystem.SHOT_HOOD);
            tableSource = "代码表 ShooterSubsystem" + note;
        }
        if (points == null) {
            points = Collections.emptyList();
            tableSource = "空表";
        }
        setTable(points);
        aim.setFlightTimeScale(Double.isFinite(scale) ? scale : 1.0);
    }

    protected void setTable(List<ShotPoint> points) {
        tablePoints = new ArrayList<>(points);
        builtFitDegree = SotmConfig.FIT_DEGREE;
        model = new ShotModel(tablePoints, builtFitDegree);
    }

    /** Panels 上改了拟合阶数就重建模型。每个循环调用一次。 */
    protected void refreshModelIfConfigChanged() {
        if (builtFitDegree != SotmConfig.FIT_DEGREE) {
            setTable(tablePoints);
        }
    }

    protected static ShotModel.Type modelType() {
        return SotmConfig.MODEL_TYPE == 1 ? ShotModel.Type.FIT : ShotModel.Type.INTERPOLATE;
    }

    protected static String modelTypeName(ShotModel.Type type) {
        return type == ShotModel.Type.FIT ? "拟合曲线" : "点间插值";
    }

    // ---------------- 射球 ----------------

    /** 云台轴心到瞄准点（跑打时是提前量后的虚拟目标）的距离，无效时返回 NaN。 */
    protected double shotDistance() {
        if (aim.isHolding()) {
            Pose pivot = TurretAimCalculator.pivotPose(drive.getPose(),
                    AutoAimConfig.PIVOT_OFFSET_FORWARD_IN, AutoAimConfig.PIVOT_OFFSET_LEFT_IN);
            Pose target = aimPoint();
            return Math.hypot(target.x() - pivot.x(), target.y() - pivot.y());
        }
        double d = aim.getShotDistance();
        return d > 0 && Double.isFinite(d) ? d : Double.NaN;
    }

    /** 给飞轮下指令；速度或 Hood 无效时退回 ShooterSubsystem 自己的默认加速。 */
    protected void commandShooter(double velocity, double hood) {
        if (!Double.isFinite(velocity) || !Double.isFinite(hood)) {
            shooter.accelerate();
            return;
        }
        shooter.setVelocityAndHood(Range.clip(velocity, 0.0, SotmConfig.MAX_VEL), Range.clip(hood, 0.0, 1.0));
    }

    protected boolean isReadyToShoot() {
        return aim.isLocked() && shooter.isReady();
    }

    /**
     * 和 TeleOp Solo 一样的送球逻辑：扣扳机先开门，过 GATE_TO_FEED_DELAY 再送球；
     * 左肩键吐球，右肩键吸球。requireReady 打开时只有云台锁定且飞轮到速才开门。
     */
    protected void runFeeder(double now) {
        boolean shootHeld = gamepad1.right_trigger > TeleOpSolo.TRIGGER_THRESHOLD;
        boolean gateOpen = shootHeld && (!requireReady || isReadyToShoot()) && !gamepad1.left_bumper;

        if (gateOpen) {
            if (Double.isNaN(gateOpenTime)) {
                gateOpenTime = now;
            }
            gate.shoot();
        } else {
            gateOpenTime = Double.NaN;
            gate.stop();
        }
        boolean feed = gateOpen && now - gateOpenTime >= TeleOpSolo.GATE_TO_FEED_DELAY;

        if (gamepad1.left_bumper) {
            transfer.setState(TransferSubsystem.State.OUTAKE);
        } else if (feed || (gamepad1.right_bumper && !shootHeld)) {
            transfer.setState(TransferSubsystem.State.INTAKE);
        } else {
            transfer.stop();
        }
    }

    // ---------------- 底盘 ----------------

    /** 和 TeleOp Solo 一样：左摇杆平移，右摇杆转向，左扳机慢速；松开摇杆时告诉云台在刹车。 */
    protected void driveFromSticks() {
        double forward = -gamepad1.left_stick_y;
        double strafe = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        drive.setPowerScale(gamepad1.left_trigger > TeleOpSolo.TRIGGER_THRESHOLD ? TeleOpSolo.SLOW_SCALE : 1.0);
        drive.drive(forward, strafe, turn);
        aim.setBraking(Math.abs(forward) < TeleOpSolo.BRAKE_STICK_THRESHOLD
                && Math.abs(strafe) < TeleOpSolo.BRAKE_STICK_THRESHOLD
                && Math.abs(turn) < TeleOpSolo.BRAKE_STICK_THRESHOLD);
    }

    protected double chassisSpeed() {
        Velocity v = drive.getVelocity();
        return Math.hypot(v.vx, v.vy);
    }

    /** drive.update → 切换上下瞄准点 → 云台更新。必须在给飞轮下指令之前调用，这样距离是本循环的。 */
    protected void updateDriveAndAim() {
        drive.update();
        FieldConstants.updateAimPointForY(drive.getPose().y());
        aim.update();
    }

    protected void addCommonTelemetry() {
        Pose a = aimPoint();
        out.addData("联盟", "%s  瞄准点 #%d (%.1f, %.1f)", alliance(), FieldConstants.AIM_POINT_INDEX, a.x(), a.y());
        out.addData("飞轮", "%.0f / 目标 %.0f   Hood %.3f", shooter.getVelocity(),
                shooter.getTargetVelocity(), shooter.getHoodPosition());
        out.addData("就绪", "云台%s  飞轮%s  必须就绪才发射: %s",
                aim.isLocked() ? "锁定" : "未锁", shooter.isReady() ? "到速" : "未到速",
                requireReady ? "开" : "关");
        out.addData("标定表", "%d 点，%s", model.size(), tableSource);
        out.addData("飞行时间比例", "%.2f", aim.getFlightTimeScale());
    }
}
