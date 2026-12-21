package org.firstinspires.ftc.teamcode.opmodes.sotm;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.opmodes.teleop.TeleOpSolo;
import org.firstinspires.ftc.teamcode.util.FieldConstants;

/**
 * 跑打比赛程序。按键和 TeleOp Solo 相同，另加 X 切换"必须就绪才发射"：
 * <ul>
 *   <li>左摇杆平移，右摇杆转向，左扳机慢速</li>
 *   <li>右扳机射球，右肩键吸球，左肩键吐球，A 翻花</li>
 *   <li>Y 跑打开关（默认开），X 必须就绪才发射开关（默认开），B 云台固定 90° / 恢复自瞄</li>
 *   <li>Back 复位到起点，十字键上/下 复位到两个靠墙点，十字键左/右 x 方向微调 1.5 in</li>
 * </ul>
 * 飞轮速度和 Hood 每个循环按"到虚拟目标的距离"从标定模型里取；模型来自主控上的标定文件，
 * 没有文件就用 ShooterSubsystem 里的表。
 */
public abstract class SotmTeleOp extends SotmOpModeBase {

    private boolean lastDpadUp, lastDpadDown, lastDpadLeft, lastDpadRight;
    private boolean lastY, lastA, lastB, lastX, lastBack;

    @Override
    protected int tableStartSource() {
        return 0;
    }

    @Override
    public void initLoop() {
        follower.update();
        Pose p = drive.getPose();
        telemetry.addData("联盟", alliance());
        telemetry.addData("Pose", "(%.2f, %.2f, %.1f°)", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("标定表", "%d 点，%s", model.size(), tableSource);
        telemetry.addData("模型", modelTypeName(modelType()));
        telemetry.addData("飞行时间比例", "%.2f", aim.getFlightTimeScale());
        telemetry.update();
    }

    @Override
    public void onStart() {
        drive.startTeleOp();
        FieldConstants.AIM_POINT_INDEX = FieldConstants.aimPointIndexForY(drive.getPose().y());
        aim.enable();
        aim.setShootOnTheMove(SotmConfig.SOTM_DEFAULT_ON);
        requireReady = SotmConfig.REQUIRE_READY_DEFAULT;
        lastLoopTime = getRuntime();
    }

    @Override
    public void run() {
        double now = getRuntime();
        double loopMs = (now - lastLoopTime) * 1000.0;
        lastLoopTime = now;

        boolean nudgeRight = gamepad1.dpad_right && !lastDpadRight;
        boolean nudgeLeft = gamepad1.dpad_left && !lastDpadLeft;
        if (gamepad1.y && !lastY) {
            aim.setShootOnTheMove(!aim.isShootOnTheMove());
        }
        if (gamepad1.x && !lastX) {
            requireReady = !requireReady;
        }
        if (gamepad1.a && !lastA) {
            flower.toggle();
        }
        if (gamepad1.back && !lastBack) {
            drive.setPose(startPose());
        }
        if (gamepad1.dpad_up && !lastDpadUp) {
            drive.setPose(resetPose());
        } else if (gamepad1.dpad_down && !lastDpadDown) {
            drive.setPose(resetDownPose());
        }
        if (gamepad1.b && !lastB) {
            if (aim.isHolding()) {
                aim.releaseHold();
            } else {
                aim.holdAngle(Math.toRadians(90));
            }
        }
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastY = gamepad1.y;
        lastX = gamepad1.x;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastBack = gamepad1.back;

        driveFromSticks();
        runFeeder(now);

        drive.update();
        if (nudgeRight != nudgeLeft && !gamepad1.back
                && !gamepad1.dpad_up && !gamepad1.dpad_down) {
            Pose pose = drive.getPose();
            double dx = nudgeRight ? TeleOpSolo.X_NUDGE_IN : -TeleOpSolo.X_NUDGE_IN;
            drive.setPose(new Pose(pose.x() + dx, pose.y(), pose.heading()));
        }
        FieldConstants.updateAimPointForY(drive.getPose().y());
        aim.update();

        refreshModelIfConfigChanged();
        double distance = shotDistance();
        double velocity = model.velocity(modelType(), distance);
        double hood = model.hood(modelType(), distance);
        commandShooter(velocity, hood);

        super.run();

        out.addData("跑打", "%s   模型 %s", aim.isShootOnTheMove() ? "开" : "关", modelTypeName(modelType()));
        out.addData("距离", "%.1f in  →  模型 %.0f / %.3f", distance, velocity, hood);
        addCommonTelemetry();
        out.addData("loop_ms", "%.1f", loopMs);
        out.update();
    }
}
