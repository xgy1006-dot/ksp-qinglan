# 青岚飞控开发入口

## 四层职责

| 层 | 源码 | 职责 |
|---|---|---|
| 界面与规划 | Source/UI、Source/Planning | 编辑条件、生成 FlightPlan、提交命令、显示 FlightSnapshot。Plans 负责组合步骤，MissionDraft 保存用户设置与航段约束。 |
| 任务引擎 | Source/Engine | FlightDirector 独占游标、回调和生命周期。Catalog 只登记键与构造方法。Authority 管理每一步的设备和清理动作。 |
| 步骤与作动 | Source/Steps | 每种 FlightStep 直接实现一种能力。姿态、有限推力、制动和热控制在本步骤内计算。用 Describe 提供显示行。 |
| 能力、型号与数学 | Source/Capabilities、Source/Profiles、Source/Math | VesselAnalysis、VehicleModel 汇总能力。标定运载火箭、盾、气动数据及双舱适配独立保存。轨道及控制算法可单独回放。 |

## 谁控制飞船

一次只运行一个计划和一个当前步骤。Start 创建步骤并取得租约，Enter 校验并接管。每帧由总控调用 Tick，物理输入通过同一总控调用 Fly 或同一步骤的 Partner。目标船也只有这一份租约。暂停冻结输出。按钮提交 Confirm、后撤或停止，界面不调用步骤。

Finish 可附上后继描述，只有总控能插入步骤和移动游标。正常交接、失败、异常、手动接管和切船都经过 Exit 和租约释放。解绑、清输入、回常速、恢复被改动的设备状态后，才能进入下一步。油门始终归零。原版合体时先检查两端是否已属于同一艘船。原版分级、真实分离、关机等任务结果不撤销。滑行断点必须重新核验并由用户确认。

例如地面返航使用起飞与交会、RCS 接近、接口对接三个步骤。目标已在物理范围时接近步骤直接完成。气捕预检不通过时，允许动力回退的计划返回新的机动请求。指定气捕来向的联合任务仍会拒绝不符的条件。数值控制内部的点火、滑行、纠偏等状态只在当前步骤内有效。

## 无大气到站任务族

`StationSite` 描述同一惯性系的表面初态、天体和被动站。各级湿质量、流量、推力线和预算经 `VacuumStack` 与 `DriveModel` 求得。纯数值层 `StationRoute` 生成连续参考弧，只供制导取样。任务初始时刻为相对时间零，位置与速度均使用 SI 单位。

离线任务的 `StationOrder.Plan()` 生成起飞入轨、转面交会和端口软接触三个平级步骤。`Catalog.RegisterStation` 负责注册，`FlightDirector` 推进计划。步骤通过 `StationBus` 读仿真设备状态，输出扭矩、油门、分级和机体系 RCS 指令，退出清空输出。末段使用 `DockGuidance`、`RcsAllocator` 和脉冲累加。48 个标称及 96 个扰动场景按软接触验收。

游戏入口 `FlightPanel.StartStation()` 调用 `Plans.Station`。总控先执行 `StationFlightStep`，再交接给原有 RCS 接近和接口对接两个步骤。实机与离线共用 StationRoute，游戏端将起飞、级间和转面交会保留在同一控制租约内，避免级间短暂失推时更换控制点。实际飞行以 Vessel、VesselAnalysis 和 LaunchStack 提供状态，按站的实测轨道基底转换惯性参考，借助 Authority 管理万向节、RCS、自动等待与控制释放。分级通过核对动作后的 StageManager 执行。既有地面返航入口仍使用 ReturnWindow。

实机在交会点关闭主机油门，使用 RCS 保持站外距离并调整姿态。要求双方各有一个可用端口，主动船端口朝前。质心距离须在 60–220 m 内，端口轴角 ≤4°、相对角速率 ≤0.04 rad/s 和相对速度 ≤0.15 m/s 须连续满足至少 1 s，才交给近距步骤。8 m 等待由 `FlightPanel.Confirm()` 放行，`PortStep` 检测两船实际合并。

`Tests/StationLive.cs.txt` 调用实验接口，`Tests/VerifyStation.py` 独立核对存档。Mun 极区至赤道站已在预对准改动前实飞。Minmus 高纬至 155° 逆行站在加入预对准后实飞通过。该入口未接入常规面板。尚未实飞验证有大气起飞到站、跨天体到站及任意两艘在轨飞船的通用交会对接。

## 扩展与验证

1. 在 Source/Steps 添加继承 FlightStep 的类，实现 Enter 和 Tick。需要时实现 Fly、Describe、Command、Exit。用 Lease 取得设备，使用 Finish 或 Fail 报告结果。禁止存储或调用其他步骤。
2. 在 Catalog.Build 加一行 `c.Add<NewStep>("新步骤");`。已有计划即可用 `new StepSpec("新步骤", data)` 引用。新增任务在 Plans 中组合描述，按需在规划页提供入口。通用视图读取 Rows、Confirm 和 Alternative。
3. 在 QingLan 目录执行 `./PackageTransfer.ps1 -FullCapture`。该命令调用 Build.ps1，自动发现子目录源码，执行结构检查、总控与租约检查、飞控和数值回归并打包。不要加 Install。Tests/DirectorLive.cs.txt 是独立副本的实飞驱动，使用 FlightPanel 的 StartReturn、Snapshot 和 Confirm。终态由 Tests/VerifyDirectorLive.py 读取 SFS 与遥测核验。

通用上升、标定上升与无大气返航分别保留。三者的级间动作、发动机假设和入轨边界不同，不能共用同一套控制律。