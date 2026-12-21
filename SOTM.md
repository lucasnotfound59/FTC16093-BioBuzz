# 跑打（Shoot On The Move）使用说明

> FTC 16093 BioBuzz。代码在 `TeamCode/.../opmodes/sotm/` 和 `TeamCode/.../subsystem/shotmodel/`。

## 有哪些程序

| Driver Station 上的名字 | 用途 |
| --- | --- |
| **跑打 Red** / **跑打 Blue** | 比赛用 TeleOp。按键和 TeleOp Solo 一样，云台边跑边自瞄，飞轮速度和 Hood 按到 HIVE 的距离自动选。 |
| **跑打标定 Red** / **跑打标定 Blue** | 练习时用：在不同位置找最佳速度和 Hood，记录成标定表；还能测跑打提前量。 |

红蓝只差瞄准点：蓝方瞄准点 = 红方瞄准点（`FieldConstants.AIM_X/AIM_Y`）左右镜像。上下两个 CELL 仍按机器人 y 自动切换。**红蓝共用一张标定表。**

TeleOp Solo、自动程序都没有改动行为，仍然用 `ShooterSubsystem` 里的表。

## 标定表存在哪

主控上的 `/sdcard/FIRST/sotm_shot_table.csv`。标定程序每记录或撤销一次就立刻保存；跑打程序启动时读这个文件，**不需要重新编译**。没有这个文件时，两个程序都用 `ShooterSubsystem.SHOT_DIST_IN / SHOT_VEL / SHOT_HOOD`。

标定程序屏幕最下面会打印能直接粘贴进 `ShooterSubsystem` 的三行数组（也会写进 logcat，标签 `RobotCore`，搜 `SOTM calibration saved`）。想让 TeleOp Solo 和自动程序也用新数据，就把它粘贴回代码。

## 跑打标定程序的按键（gamepad1）

| 按键 | 定点标定模式（默认） | 跑打测试模式 |
| --- | --- | --- |
| 左摇杆 / 右摇杆 / 左扳机 | 平移 / 转向 / 慢速 | 同左 |
| 右扳机 | 射球 | 射球 |
| 右肩键 / 左肩键 | 吸球 / 吐球 | 同左 |
| 十字键 上 / 下 | 飞轮速度 +10 / −10 | — |
| 十字键 右 / 左 | Hood +0.01 / −0.01 | 飞行时间比例 +0.05 / −0.05 |
| A | 记录当前点 | （不记录） |
| B | 撤销上一次记录 | 撤销上一次记录 |
| Y | 切到跑打测试 | 切回定点标定 |
| X | "必须就绪才发射"开关 | 同左 |
| Back | 速度/Hood 偏移清零 | — |
| 左摇杆按下 / 右摇杆按下 | 翻花 / 复位到起点位姿 | 同左 |

步长都在 Panels 的 `SotmConfig` 里改（`CAL_VEL_STEP`、`CAL_HOOD_STEP`、`CAL_SCALE_STEP`）。

## 标定步骤

### 1. 定点标定：找每个距离的最佳速度和 Hood

1. 机器人放在起点位姿：**场地正中间 (70.75, 70.75)，车头朝 +y**（`SotmConfig.START_X/Y/HEADING_DEG`，红蓝相同），云台朝正前方。选 **跑打标定 Red**（或 Blue），INIT，START。
2. 开到一个位置停稳。屏幕上"距离"是云台轴心到瞄准点的距离。
3. 飞轮和 Hood 先用模型在这个距离的**建议值**（点间插值）。试射。
4. 用十字键微调（屏幕显示"偏移"），直到稳定命中。**尽量少改**：同一个距离，"速度高 + Hood 低"和"速度低 + Hood 高"都可能进，相邻的点用同一类组合，插值出来的中间值才靠谱。
5. 按 **A** 记录。底盘速度超过 2 in/s 不让记录。离已有点 1 in 以内会**替换**旧点（重测优先用新数据）。记录后偏移自动清零，指令不跳。
6. 换下一个位置，重复。建议从近到远，每 3–5 in 一个点，覆盖比赛会用的距离范围。测错了按 **B** 撤销。

点表里每个点后面有"残差"（测量值减拟合曲线）。标了 ⚠ 的点偏离曲线较多，可能是测错了，值得重测一下。

想从头开始：在 Panels 把 `SotmConfig.CAL_START_SOURCE` 设成 `2`（空表）或 `1`（代码表）再 INIT，第一次记录会覆盖文件。

### 2. 飞行时间：让跑起来也能打进

跑打时云台瞄的是"提前量后的虚拟目标" = HIVE − 底盘速度 × 飞行时间。飞行时间来自 `AutoAimConfig.FLIGHT_DIST_IN / FLIGHT_TIME_SEC`，**现在这张表看起来是占位值**（24→144 in 均匀 0.45→0.95 s），需要实测：

- **推荐先测表本身**：手机慢动作在 3–4 个距离拍"出球 → 入框"的时间，填进 `FLIGHT_TIME_SEC`（Panels 可实时改，确认后抄回代码）。
- **再用整体比例微调**：标定程序按 **Y** 进入跑打测试，匀速横着开过 HIVE 前方并射球：
  - 球落点**偏向车运动的方向** → 提前量不够 → 十字键**右**（比例变大）
  - 球落点**偏向反方向** → 提前量太多 → 十字键**左**（比例变小）

  比例会存进同一个文件，跑打程序启动时自动读取。

## 跑打比赛程序

- 按键和 TeleOp Solo 一样：Y 跑打开关（默认**开**），A 翻花，B 云台固定 90°/恢复自瞄，Back 复位起点，十字键上/下 复位靠墙点，十字键左/右 x 微调。
- 起点是**场地正中间、车头朝 +y**（不是 TeleOp Solo 的起点）。从自动程序接着开时用自动结束时的位姿，不用起点。
- **新增 X**：切换"必须就绪才发射"（默认**开**：扣扳机后只有云台锁定且飞轮到速才开门送球）。如果比赛中发现老是不出球，按 X 关掉。
- 用哪种模型：Panels 里 `SotmConfig.MODEL_TYPE`，`0` = 点间插值（默认），`1` = 拟合曲线；`FIT_DEGREE` 是拟合阶数（默认 2）。两种都可以当场切换对比。

## 第一次上场请检查

1. **蓝方瞄准点**：镜像后是 (83.5, 53) / (83.5, 87)。请在蓝方 HIVE 前确认云台确实对准。
2. **蓝方十字键左/右微调方向**：沿用红方的方向（右 = x 增大），如果蓝方操作手觉得反了告诉我。
3. 标定表文件能正常保存：标定程序屏幕"文件"一行应显示"已保存 N 点"。
4. 用默认数据（代码表）先开一次 **跑打 Red**，确认不跑打时命中率和 TeleOp Solo 一样。

## 代码结构

- `subsystem/shotmodel/ShotModel`：距离 → (速度, Hood)，点间插值和最小二乘多项式拟合两种；纯 Java，有单元测试。
- `subsystem/shotmodel/ShotTableEditor`：记录（近点替换）和撤销。
- `subsystem/shotmodel/ShotTableStore`：CSV 读写（先写临时文件再改名，防止断电写坏）。
- `opmodes/sotm/SotmOpModeBase`：公共的硬件初始化、开车、送球、红蓝瞄准点、读表。
- `opmodes/sotm/SotmTeleOp(Red/Blue)`、`SotmCalibration(Red/Blue)`、`SotmConfig`。
- 改动的旧文件（默认行为不变）：`ShooterSubsystem` 加了 `setVelocityAndHood`；`AutoAimSubsystem` 加了可设置的瞄准点和飞行时间比例；`TurretAimCalculator.solveMovingShot` 加了时间比例参数。
- 单元测试：`TeamCode/src/test/java/...`，Android Studio 里右键运行，或 `./gradlew :TeamCode:testDebugUnitTest`。
