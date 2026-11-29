# FtcRobotController — FTC 2026 赛季机器人代码

FIRST Tech Challenge 官方 SDK 仓库（**v12.0**）的团队工作副本。
上游：<https://github.com/FIRST-Tech-Challenge/FtcRobotController.git>，`origin` 仍指向上游，**推不动**——团队远端需另行配置。

## 1. 目录结构

| 路径 | 说明 |
|---|---|
| `TeamCode/` | **团队代码唯一开发位置**，所有 OpMode 写在这里 |
| `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` | OpMode 包目录 |
| `FtcRobotController/` | SDK 本体 + 官方示例 `external/samples/`，**只读参考，不改** |
| `build.common.gradle` | 共享构建配置（compileSdk 30 / minSdk 24 / targetSdk 28 / Java 8） |
| `build.dependencies.gradle` | FTC 依赖版本（`org.firstinspires.ftc:*:12.0.0`） |
| `local.properties` | 本机 Android SDK 路径，**已被 .gitignore 排除**，不入库 |
| `gradlew` / `gradlew.bat` | Gradle Wrapper 9.1.0 |

## 2. 现有 OpMode

| 文件 | `@TeleOp` 名 | 说明 |
|---|---|---|
| `TeleopMain2.java` | `Teleop 1145 test` | 麦轮底盘 + goBILDA Pinpoint 场地坐标驱动 + 360° 炮台 + 发射/吸球状态机 |

## 3. 硬件配置（Driver Station 上的 name 必须逐字一致）

真机当前使用的配置：`/sdcard/FIRST/Test1121.xml`（另有旧的 `33982robot.xml`）。

| 配置名 | 类型 | 挂载 | 方向 | 备注 |
|---|---|---|---|---|
| `front_left_drive` | DcMotor | 控制 Hub motor 0 | **REVERSE** | goBILDA 5202 |
| `back_left_drive` | DcMotor | 控制 Hub motor 1 | **REVERSE** | goBILDA 5202 |
| `left_shooter` | DcMotor | 控制 Hub motor 2 | **REVERSE** | goBILDA 5202 |
| `intake` | DcMotor | 控制 Hub motor 3 | FORWARD | goBILDA 5202 |
| `front_right_drive` | DcMotor | 扩展 Hub motor 0 | FORWARD | goBILDA 5202 |
| `back_right_drive` | DcMotor | 扩展 Hub motor 1 | FORWARD | goBILDA 5202 |
| `right_shooter` | DcMotor | 扩展 Hub motor 2 | FORWARD | goBILDA 5202 |
| `shooter_servo` | Servo | 控制 Hub **servo 0** | — | 炮台，**360° 位置型**，无拖链、无软件限位 |
| `pinpoint` | GoBildaPinpointDriver | 控制 Hub I2C bus 1 / port 0 | — | 里程计 |

方向由代码 `init()` 里的 `setDirection(...)` 设置，Driver Station 上**不用**再勾反向。

**注意**：扩展 Hub 未连接时，`hardwareMap.get(..., "front_right_drive")` 会抛
`IllegalArgumentException`，OpMode 在 init 阶段直接终止；RC 日志会先打
`Expansion Hub 2 was missing at startup. Robot Restart required for hub operation.`
这种情况需要插好 RS485 线并重启机器人，改代码没用。

## 4. 手柄映射（gamepad1）

| 输入 | 动作 |
|---|---|
| 左摇杆 Y/X | 场地坐标系平移（Y 取反后传入） |
| 右摇杆 X | 原地旋转 |
| `b` | 吸球：`intake` 正转 + 双 shooter 反转 0.5 |
| `right_bumper` | 发射：shooter 基准功率 `0.80`（仿真标定），触发供球状态机 |
| `dpad_left` / `dpad_right` | 炮台点动，每循环 2°（约 100°/s） |

发射时序：RB 按下 → 软启动（约 1 s 爬到满功率）→ 判定飞轮到速（无编码器：时间 + 电压回落）→ 0.15 s 后供球；
松手立即断电滑行。状态迁移会打印到 logcat，可用于标定 `SHOOTER_SPINUP_SECONDS`。

自动路径（`autoDriveRunWithCondition`）与自动对靶（`shootAtTarget`）已实现但**默认注释**，
需要时在 `loop()` 里取消注释并绑定按键。

## 5. 关键常量

- Pinpoint 安装偏差：`X_POT_OFFSET_LEFT_MM = 104.9`、`Y_POT_OFFSET_FORWARD_MM = 72.311`
- 炮台相对底盘：`TURRET_OFFSET_X_MM = -110.737`、`TURRET_OFFSET_Y_MM = 0`
- 炮台行程：`0°–360°`，线性映射到 servo `0.0–1.0`，**不做钳位**
- 炮台标定：零位在 `init()` 时按舵机**实测位置**记录（开机不主动拨动炮台），
  装反时把 `TURRET_SERVO_REVERSED` 改成 true；实测零位为 `0.0`
- 场地：12 ft = 144 in，分 6 格，`ZONE_SIZE_INCHES = 24`
- 控制增益：`DRIVE_KP = 1/500`、`TURN_KP = 1/2`
- 航向锁定（无头模式核心）：`HEADING_KP = 1.20`、`HEADING_KD = 0.10`、修正上限 `MAX_HEADING_CORRECTION = 0.35`、角速度低通 `0.35`
- 13 kg 重车参数：轮端功率爬升 `0.05`/循环、下降 `0.12`/循环；平移上限 `0.90`、旋转上限 `0.85`
- 电源分配：标称 `12.6 V`；`BROWNOUT_VOLTAGE = 9.8`、`CRITICAL_VOLTAGE = 8.8`，
  欠压时驱动功率线性收到 `LOW_VOLTAGE_DRIVE_SCALE = 0.55`
- shooter 续航：软启动 `0.03`/循环；判速超时 `3 s`；到速后 `0.15 s` 供球；电压补偿系数 = 12.6 / 实测电压
- shooter **没接编码器**（`SHOOTER_ENCODER_AVAILABLE = false`）：改用「时间模型 + 电压回落」判到速，
  `SHOOTER_SPINUP_SECONDS = 2.0`、`SHOOTER_VOLTAGE_RECOVERY_MARGIN = 0.45 V`；
  接好编码器后把这个常量改 true，即可切回转速判据（还能进一步做转速闭环省电）
- 距离-功率标定表：2.00 m→0.80、2.25 m→0.82（`SHOOT_DISTANCES_M` / `SHOOT_POWERS`）
- **shooter 基准功率 `SHOOTER_POWER = 0.92`**：实测（01:02 连射 4 发）第 1 发高约 10 cm、第 2–3 发正常、
  第 4 发低约 3 cm，工作点已在命中窗口上沿；连射时飞轮被逐颗球带慢，故基准取 0.92 并在供球期间按
  `FEED_POWER_RAMP_PER_SECOND = 0.020/s` 爬升补功率
- **电压补偿只跟静置电压**（`restVoltage`，仅 shooter 不转时更新）：之前用瞬时电压补偿形成正反馈，
  实测把 0.80 推回到 0.93–1.00，等于没改
- shooter 实测电流：起转峰值 **6.5–7.3 A**，5 s 后降到 **4.2–4.4 A（约峰值的 64%）**，
  所以「跌到 45%」判据永远不成立、每次都是 5 s 硬超时放行

## 6. 构建与验证

```powershell
# Gradle 9.1.0 不支持 JDK 27，必须用 JDK 21
$env:JAVA_HOME = "C:\Program Files\Eclipse Adoptium\jdk-21.0.11.10-hotspot"
Set-Location "D:\projectD03\FRC\FTC\2026\program\FtcRobotController"

# 只验证 Java 编译（最快，日常用这个）
.\gradlew.bat :TeamCode:compileDebugJavaWithJavac

# 打包 APK（实测可直接成功，不需要 NDK）
.\gradlew.bat :TeamCode:assembleDebug

# 部署到 Control Hub
adb connect 192.168.43.1:5555
adb install -r TeamCode\build\outputs\apk\debug\TeamCode-debug.apk
```

前置条件：

| 项 | 状态 / 要求 |
|---|---|
| JDK | **21**（Adoptium 或 Android Studio 自带 JBR）；系统默认 JDK 27 **不能用** |
| `platforms;android-30` | compileSdk 30 必需，已安装 |
| `ndk;21.3.6528147` | 未安装，但 `assembleDebug` 实测可产出 APK（约 49 MB），不阻塞 |
| Gradle | 9.1.0，Wrapper 自动下载 |

产物：`TeamCode/build/outputs/apk/debug/TeamCode-debug.apk`

## 7. 已实现项与状态

1. `shooterPowerForDistance()`：基于 2.00 m–2.25 m 距离-功率表做分段线性插值与边界钳位。
2. 炮台：`turretHeadingRadians()` / `turretSetHeadingRadians()` 按 0–360° 线性映射，无软件限位；
   `turretPose()` 修正了原先 Y 轴漏乘 `sin` 的坐标变换错误。
3. `shootAtTarget()`：解算炮台指向并按距离给功率，带 `TURRET_SETTLE_SECONDS` 到位等待，未对准时归零。
4. 无头（field-centric）驾驶 + **航向锁定 PD**：每次开始平移锁存一次航向，之后只用旋转量把偏航拉回，
   角速度做低通阻尼；松杆时有单向阻尼制动。**不做横向 cross-track 纠偏**——无头模式下它和航向保持互相打架。
5. `buildPath()`：按 6 格分区生成绕开中央区域的 L 形路径，到位后交还手动控制。
6. 里程计掉线时自动退回车体系驾驶，不让整局停摆。
7. **电源分配与续航**：shooter 软启动限流 + 判到速（有编码器看转速，没接则用时间 + 电压回落）+ 电压动态补偿
   （指令 = 基准 × 12.6 V / 实测电压）；欠压时驱动功率线性让电，避免拉穿电池。

## 8. 设备与部署（真机事实）

| 项 | 值 |
|---|---|
| Control Hub | `adb connect 192.168.43.1:5555`，Android 7.1.2 |
| RC app | `com.qualcomm.ftcrobotcontroller` 12.0 |
| TeamCode APK 包名 | 与 RC **相同**（`build.common.gradle` 里 `applicationId 'com.qualcomm.ftcrobotcontroller'`），安装即覆盖 RC |
| 机器人上的 OnBot Java | `/sdcard/FIRST/java/src/org/firstinspires/ftc/teamcode/`，与仓库代码**已经分叉** |
| teleop 日志 | `/sdcard/FIRST/logs/teleop_*.csv`（逐电机电流/功率、电池电压、位姿、按键） |
| match 日志 | `/sdcard/FIRST/matchlogs/*.txt`（每次 OpMode 的 logcat） |

真机实测数据（2026-11-29 teleop 日志，13 kg 车）：平移 p95 约 930 mm/s，旋转 p95 约 177 °/s、
峰值 431 °/s；驱动电机峰值电流 6.5–8.6 A；电池 13.02 V 最低掉到 9.11 V。航向逆时针为正已由
「右摇杆正 → heading 递减」验证。

航向修正有效性（2026-11-30 00:09 那次跑，103 条 `hold` 调试日志）：`corr` 与后续 `Δrate` 相关性 **−0.58**
（强修正段 −0.64），说明符号正确、确实在抑制偏航；但 **17/42 帧顶在 0.15 的权限上限**，
且旧实现的航向基准 45% 的采样点被重置（基准一直在追着漂移走），所以锁不住。这两点已在新版修正。

## 9. 改动约定

- 新 OpMode 一律放 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`，`package org.firstinspires.ftc.teamcode;`
- 不修改 `build.common.gradle`、`build.dependencies.gradle`、`build.gradle` 的 FTC 版本号——随 SDK 升级。
- 不使用 `@Disabled` 的 OpMode 不会出现在 Driver Station 列表。
- 自定义构建配置写在 `TeamCode/build.gradle`，不要改共享文件。
- 提交前至少跑通 `:TeamCode:compileDebugJavaWithJavac`。
- 仓库代码与 OnBot Java 那份是两个分支，改完记得决定哪边是真源，别两边各改一版。
