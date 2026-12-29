# KSP 物理计算与程序接口技术手册

青岚飞控 · KSP 1.12.5.3190 · Windows x64 · 原版气动与分段二体轨道 · 工程参考版 1.2

## 01　开发决策速查

**建议先用游戏读数建立基线，再用独立求解器寻找候选解，最后回到游戏核验。** 青岚已实现飞翼控制、气动遥测、轨道转移和伴飞等待点规划。第 4.6 至 4.9 节列出转移插件接口、算法和游戏副本测试。近距进近和自动对接仍处于设计阶段。

| 要解决的问题 | 游戏能提供什么 | 青岚需要实现什么 | 主要失败信号 |
|---|---|---|---|
| 此刻机翼和机体承受多大力 | `Part`、`ModuleLiftingSurface` 的力和方向 | 统一坐标、逐件投影、估计力矩 | 合力重复计入、单位差千倍 |
| 开裂舵应打开几度 | 舵面指令、当前开度、部件气动力 | 动压调度、响应辨识、侧滑反馈 | 指令与实际角不一致、左右串扰 |
| 未来某时刻在哪里 | `Orbit` 在指定轨道段上的位置、速度 | 分段选择、边界与参考系转换 | 跨越机动节点或引力边界后轨迹失真 |
| 怎样转移更省燃料 | 天体参数、机动节点、点火前后轨道 | 霍曼、Lambert、多圈搜索、有限推力校正 | 抵达速度过大、点火窗口不足 |
| 为什么没有最近点标志 | 目标轨道、候选最近点、轨道段 | 同时刻距离搜索、边界检查、误差报告 | 漏掉第一圈、切触或两次近遇 |
| 如何从交会到对接 | 目标类型、端口位姿、刚体速度、RCS 模块 | 速度匹配、进近走廊、制动、退避 | 质心相对静止，端口仍在横移 |

**证据标记**　“本机”来自本机程序集、配置或工程源码。“记录”来自既有 QL-01 遥测。“参考”来自外部文档或其他模组。“建议”是待实现设计。公开签名只能证明接口存在，调用顺序、单位和副作用需要另行核对。

**配套文件**　[接口清单](API.txt) · [只读样例](ReadOnly.cs) · [纯数学函数](MathCore.cs) · [数值检查](Checks.cs) · [重建接口清单](Extract.ps1) · [编译与检查](Verify.ps1)。网页版末尾可按类型展开签名，搜索框也能查到折叠内容。

## 02　数据、坐标与执行时机

### 2.1　数据从哪里来

| 入口 | 读数和单位 | 使用边界 |
|---|---|---|
| `Planetarium.GetUniversalTime()` | 通用时间 UT，秒，double | 机动、轨道传播、交会统一用绝对 UT。不可把剩余秒数直接传入 |
| `TimeWarp.fixedDeltaTime` | 当前物理步长，秒 | 在飞控回调中积分。暂停、跳时、切船后清空导数历史 |
| `FlightGlobals.ActiveVessel`、`FlightGlobals.fetch.VesselTarget` | 活动载具、当前 ITargetable | 先检查 ready、fetch 和 null。目标可能是天体、载具、对接口 |
| `v.mainBody`、`v.orbit.referenceBody` | 当前主天体、该轨道段的中心天体 | 预报段应使用对应段的 referenceBody |
| `v.GetTotalMass()`、`ModuleEngines.finalThrust` | 吨、千牛 | kN/t 的数值等于 m/s²。将推力标量相加只适用于推力方向近似平行 |
| `v.altitude`、`v.radarAltitude` | 海拔、雷达高度，米 | 定高和地形净空分开处理。轨道半径从天体中心量起 |
| `v.srf_velocity`、`v.obt_velocity` | 速度，m/s，当前世界轴向 | 前者相对地表，后者用于轨道运动。原版无风时地速可作整机空速近似 |
| `v.ReferenceTransform`、`v.referenceTransformId` | 当前控制点和标识 | 切换“从这里控制”后重新标定。对接口朝向另取端口变换 |

### 2.2　四套基准不可混用

1. **轨道原生轴**。同一中心天体、同一 UT 下用 `getRelativePositionAtUT` 与 `getOrbitalVelocityAtUT` 成对计算。只做距离、点积和速度模时可以全程保留原生轴。
2. **世界轴向的天体中心坐标**。将上述位置和速度均作 `.xzy` 交换后可与相同轴向的方向量比较，位置原点仍是中心天体。交换两轴会改变手性，叉积和法向符号需要重算。不要对 `v.srf_velocity`、Unity Transform 或已转换的量再次交换。参考 [MechJeb 的坐标适配](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/OrbitExtensions.cs)。
3. **QL-01 机体系**。本项目选机头为控制点，用 `t.up` 表示前，`t.right` 表示右，`t.forward` 表示下。参见 [FlightPanel.cs](../Source/FlightPanel.cs) 的 Read。换控制点后先做轴向检查。
4. **目标端口系**。本机 `ModuleDockingNode.GetFwdVector()` 取 `nodeTransform.forward`。进近轴取目标口向外法线。端口中心与飞船质心通常不同。Unity 世界坐标可能因浮动原点移动，跨帧保存世界位置再相减会产生伪速度。

**计算约定**　轨道数学使用 double，米、秒、弧度。界面才转度。KSP 的 `Orbit.inclination`、`LAN`、`argumentOfPeriapsis` 常用度，`meanAnomalyAtEpoch`、真近点角计算用弧度。构造测试优先选择明确带坐标系的位置速度向量。零偏心率时近心点方向不唯一，零倾角时升交点不唯一，比较状态向量更可靠。

### 2.3　读数、预测、控制分离

- **读取**。在主线程复制同一物理时刻的数据，记录 UT、vessel.id、参考天体、控制点、目标 ID 和轨道段边界。飞行中的气动力读数需要 `loaded && !packed` 且物理已运行。远处目标若有有效轨道，可只做轨道传播。
- **计算**。耗时搜索只接收数值副本。不要把 Unity 组件、活动 Orbit、FloatCurve 或 Transform 直接交给工作线程。若调用游戏方法，在主线程分帧执行。返回结果时核对来源、时间和机动计划版本。
- **写入**。现有 `v.OnFlyByWire += Fly` 只在活动载具需要时订阅，切船和卸载时对原对象解绑。姿态轴和 `FlightCtrlState.X/Y/Z` 通常在 −1 到 1 间，油门在 0 到 1。用一个控制权仲裁点，防止 SAS、人工输入和插件同时写同一轴。
- **失效**。载具切换、分离、对接、读档、暂停、时间加速、目标改变及求解超时都应使旧请求失效。检查 `onVesselChange`、`onVesselWasModified`、`onPartCouple`、`onPartUndock`。有无信号和控制权限在执行前重新判断。原版飞行中 `FLYING` 的门槛不能照搬到轨道控制器。

## 03　空气动力学与开裂式阻力舵

### 3.1　从动压到气动力

在纯空气、无风、低转速的近似下，设 ρ 为密度（kg/m³），V 为空速（m/s），S 为选定的参考面积（m²）。

```text
q_Pa = ρ V² / 2                       q_kPa = q_Pa / 1000
L_N  = q_Pa S CL                      D_N   = q_Pa S CD
M    = V / a                          a 为当地声速
```

固定密度、构型和系数时，速度加倍，动压和对应气动力变成四倍。变迎角、跨声速、舵偏、遮挡和高度变化都会破坏固定系数假设。升力诱导阻力是机翼产生升力时的代价之一。理论近似 `CDi = CL²/(π e AR)` 适用于相应有限翼模型，e 为效率因子，AR 为展弦比。原版有自己的翼面曲线，不能把该项直接叠加到游戏读数。参考 [NASA 升阻比](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/Lift-to-Drag-Ratio/) 和 [诱导阻力](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/induced-drag-coefficient/)。

| 需求 | 直接读取或调用 | 自己处理 |
|---|---|---|
| 当前大气 | `v.atmDensity`、`dynamicPressurekPa`、`mach`、`speedOfSound` | 对比 `ReadOnly.AirNow` 的重算动压，记录同刻偏差 |
| 预估其他高度 | `body.GetPressure(h)`、`GetTemperature(h)`、`GetDensity(P,T)`、`GetSpeedOfSound(P,ρ)` | P 用 kPa，T 用 K，h 用米。单高度温度近似未覆盖所有局地温度修正 |
| 翼面当前载荷 | `ModuleLiftingSurface.liftForce`、`dragForce` | 按部件累加，控制面也继承该类型，每个模块只计一次 |
| 机体与遮挡 | `part.dragVectorDir`、`dragScalar`、`DragCubes.LiftForce`、`bodyLiftScalar`、`ShieldedFromAirstream` | 区分局部和世界方向，屏蔽件、货舱、整流罩及部件状态变化要更新 |
| 舵角 | `deploy`、`deployAngle`、`deployInvert`、`currentDeployAngle` | 区分控制指令与当前展开角。核对镜像、速率和模块实际响应 |
| 未来姿态下的载荷 | `SetupCoefficients`、`GetLiftVector`、`GetDragVector` | 局部点速度、舵偏后的几何、气动遮挡、压力单位和副作用均由调用方负责 |

**本机核对出的关键区别**　`Part.dynamicPressurekPa` 是 kPa。原版普通翼面在纯空气工况下将动压乘 1000 后送给升阻力方法的 `Q` 参数，即 Pa。浸水分支还混合水动力项。`GetLiftVector` 和 `GetDragVector` 会写入模块的 `liftScalar`、`dragScalar`。`DragCubes.SetDrag` 也会更新状态。实时仪表应优先读取已有的力，离线扫角使用曲线副本或隔离试验件，避免改写正在飞行的部件。

### 3.2　查原版配置与调用链

[Physics.cfg](../../Physics.cfg) 的行号对应本机文件。配置曲线的 key 包含输入、输出和切线，不能只对相邻节点作线性插值就宣称复现原版。

| 行号 | 数据 | 含义 |
|---|---|---|
| 129–134 | `dragMultiplier=8`、`dragCubeMultiplier=0.1`、`liftMultiplier=0.036`、`liftDragMultiplier=0.015`、`bodyLiftMultiplier=18` | 各自作用在不同计算环节，绝不可全部相乘充当整机 CD |
| 137–204 | DRAG_TIP、SURFACE、TAIL、MULTIPLIER、CD、CD_POWER、PSEUDOREYNOLDS | 面朝向、马赫数、阻力立方体和伪雷诺数修正 |
| 205–246 | Default 下的 lift、liftMach、drag、dragMach | 迎角曲线横坐标基于正弦或法向点积。翼面马赫修正与机体修正分开 |
| 249 起 | BodyLift 等其他曲线 | 使用模块实际指定的曲线组，不把 Default 当作所有件的行为 |

默认翼面在局部迎角 30° 时，输入 sin(30°)=0.5，对应升力曲线 0.9026583、阻力曲线 0.24。45° 对应约 0.5926583 和 1.7。峰值从曲线读取，不能据此断定整机失速角或舵片机械限位。

**原版翼面计算顺序**　`FixedUpdate` 取得部件速度与压力，`SetupCoefficients(pointVelocity, out nVel, out liftVector, out liftDot, out absDot)` 生成方向和系数输入。之后调用 `GetLiftVector(liftVector, liftDot, absDot, Q, mach)` 和 `GetDragVector(nVel, absDot, Q, mach)`。三参数阻力重载会取部件当前马赫数。`FlightIntegrator.UpdateAerodynamics` 另行更新机体的阻力立方体。这里是调用关系摘要，未复刻遮挡、控制面分段或全部水动力分支。[翼面 API 参考](https://kspmoddinglibs.github.io/KSPDocsSite/class_module_lifting_surface.html) · [Trajectories 预测模型](https://github.com/neuoy/KSPTrajectories)

### 3.3　整机力、力矩与舵效

青岚现用 [Aerodynamics.ReadForces](../Source/Aerodynamics.cs) 估算当前载荷。先按 `−part.dragVectorDir × part.dragScalar` 取机体阻力（这里是向量乘标量）。无升力模块的部件另将局部体升力旋到世界系，去掉沿速度方向的分量。再加各翼面的合力，跳过已屏蔽件。以地速方向 u、当地向上方向 h 为基准：

```text
s = unit(h × u)                  n = u × s
D = −F总 · u                     N = F总 · n               Y = F总 · s
τ = Σ [(p施力点 − p质心) × F部件]                         单位 kN·m
```

接近零速或竖直飞行时 u 或 s 无法可靠归一化，输出无效标记。N 是航迹垂直面内的法向分量，机翼倾斜时不能代表全部升力。机体与翼面阻力按来源分组，和寄生、诱导阻力的物理分类不同。`WCoM`、`CoLOffset`、`CoPOffset` 不能保证给出每一种力的真实施力点。估算力矩要记录所用近似并以实测角加速度核对，不能用整机合力乘单一力臂。

QL-01 的日志角度为 `α=atan2(v·下,v·前)` 和 `β=atan2(v·右,v·前)`。后者是本控制器的水平投影角，正值表示速度在机头右侧。标准三维侧滑角可用 `asin(clamp(v·右/|v|,−1,1))`。大迎角下两者不同。要预测翼尖载荷，还需用该点相对空气的速度，包含转动项 `ω × r`，并去除参考系运动。

[SplitRudder.cs](../Source/SplitRudder.cs) 只识别名为 QL-01、横向距离至少 6 m、四片常规三轴均锁定的外侧舵面。它用 β、滤波后的变化率和偏航输入调度开度，按动压平方根倒数近似缩放，单片指令上限 8°。这是本机调参值。上下片相反偏转可部分抵消法向力变化，额外阻力形成偏航力矩。右侧额外 1 kN、横向臂长 7.53 m 时，单看该项约为 7.53 kN·m。

### 3.4　用已有飞行数据回算

[QL-01 遥测](../Records/QL-01.csv) 为历史记录，采样间隔约 0.52 s。`left_deg/right_deg` 是单片指令，`track_deg` 是地面航迹，`heading_deg` 是机头航向。

| 时刻 s | 右 / 左舵 ° | 机头 / 航迹 ° | 侧滑 ° | 阻力 kN | 海拔 m |
|---|---|---|---|---|---|
| 304.37 | 0 / 0 | 88.48 / 88.43 | −0.05 | 69.54 | 549.0 |
| 304.89 | 3.11 / 0 | 88.65 / 88.42 | −0.20 | 72.32 | 549.0 |
| 305.41 | 0 / 4.54 | 89.81 / 88.44 | −1.33 | 79.48 | 549.0 |
| 305.93 | 0 / 2.38 | 89.84 / 88.50 | −1.36 | 75.98 | 549.0 |
| 308.01 | 0 / 0 | 88.48 / 88.51 | +0.03 | 68.87 | 548.7 |

首行用 ρ=1.0549、V=226.56 重算 q=27.0737 kPa，记录为 27.072 kPa。两者接近。机头短暂转动约 1.36°，航迹只改变约 0.08°。这组数据支持短脉冲纠偏，无法证明持续转弯能力，也不能将整机阻力增量全部归给单片阻力舵。

**下一项辨识建议**　在相近质量、油门和起落架条件下，按动压、马赫数和迎角分组。每组先记录中立基线，再做左右同幅短脉冲。逐物理帧保存实际角、β、角速度、力矩估算、反作用轮和 SAS 状态。用同工况差分估计舵效和延迟，验证反向纠偏。没有样本覆盖的区域禁止直接外推增益。

## 04　轨道传播与转移

### 4.1　先选轨道段，再求位置速度

原版把轨迹拆成若干段，在一段内用一个中心天体描述飞行。机动节点、引力作用范围（SOI）切换都会改变后续段。`v.orbit` 是当前轨道，单独延长它可能错过下一次机动或遭遇。[kOS 的轨道段说明](https://ksp-kos.github.io/KOS/structures/orbits/orbit.html) · [Orbit 接口](https://kspmoddinglibs.github.io/KSPDocsSite/class_orbit.html)

| 方法或字段 | 直接用途 | 注意事项 |
|---|---|---|
| `solver.FindPatchContainingUT(ut)` | 在当前飞行计划中选择轨道段 | 核对 `activePatch`、`StartUT`、`EndUT`、`referenceBody` 和机动计划。无段时报告覆盖不足 |
| `o.getRelativePositionAtUT(ut)`、`o.getOrbitalVelocityAtUT(ut)` | 段内同一 UT 的相对位置与惯性速度 | 原生轴，位置相对中心天体。不同参考天体不能直接相减 |
| `o.GetOrbitalStateVectorsAtUT(ut,out r,out v)` | 一次得到状态向量，另有 Orbit.State 重载 | 注意 out 参数，不能把 double 返回值当成距离。换接口前与上述成对查询比对 |
| `o.GetRadiusAtUT(ut)`、`o.TrueAnomalyAtUT(ut)` | 半径和真近点角 | 半径含天体半径。高偏心率段不要只按等时间隔粗采样 |
| `new Orbit(o)`、`copy.UpdateFromStateVectors(r,v,body,ut)` | 根据假设点火后的状态构造独立转移段 | 使用原生轴和天体相对状态。不要在活动载具轨道上试算，不依赖复制的下一段 |
| `body.gravParameter`、`Radius`、`atmosphereDepth`、`sphereOfInfluence` | μ、表面基准半径、大气厚度、引力范围半径 | 每次读取当前天体参数。数值有效性和无穷远边界单独处理 |

**推荐流程**　把本船和目标的轨道段起止时间取并集，用相邻时刻分割搜索窗。每个子窗内固定两条轨道及参考系。边界同时检查前后段，机动时刻允许速度跳变。对最终无界段显式给出搜索终点。绝不把 NaN、过期段或未知覆盖当作零距离。

不同天体之间先找共同祖先。在同一 UT、相同轴向下逐层累加各子天体相对父天体的位置与速度。转换到新中心时同时减去该天体的位置和速度。避免拿当前 `body.position` 代替未来 UT 的天体位置。在日心系再转换到行星系后，用正反向变换的残差检验结果。

### 4.2　先做一条有解析答案的基线

**适用范围**　同一中心、共面、同向、圆轨道、瞬时两次点火。霍曼转移给出基线，未涵盖倾角、目标提前量以外的复杂约束。r₁、r₂ 是轨道半径，正向速度沿顺行方向。参考 [霍曼转移](https://orbital-mechanics.space/orbital-maneuvers/hohmann-transfer/) 与 [转移相位](https://orbital-mechanics.space/interplanetary-maneuvers/interplanetary-transfer-phasing/)。

```text
a = (r₁ + r₂)/2
Δv₁ = √(μ/r₁) [√(r₂/a) − 1]
Δv₂ = √(μ/r₂) [1 − √(r₁/a)]
T = π √(a³/μ)
φ = π − T √(μ/r₂³)                     出发时目标相对本船的超前角，按 2π 归一
成本 = |Δv₁| + |Δv₂|
```

**可复算例**　取测试常数 μ=3.5316×10¹² m³/s²、R=600000 m，海拔 80 km → 120 km。输入半径分别为 680000 m、720000 m。得到顺行 32.3269 m/s，滑行 979.064 s，再顺行 31.8682 m/s，总计约 64.1951 m/s。出发时目标应领先约 7.4477°。仅改变轨道高度不需要目标相位。向内转移时两次变轨的有符号量均为负。

若当前相位为 φ₀，定义 nᵢ=√(μ/rᵢ³)，解 `φ₀+(n₂−n₁)t=φ+2πk`，取最小非负 t。平均运动几乎相等时，等待时间对误差异常敏感。同圆同速且相位不符，应先设计调相轨道。两轨道面夹角由法向点积得到，不能只相减倾角。共同交点、速度大小相同且仅改方向时，`Δv=2v sin(Δi/2)`。一般情况直接算 `|v后−v前|`。在较低速度处变轨通常更省，须同时满足交点和到达时刻。[变轨平面计算](https://orbital-mechanics.space/orbital-maneuvers/plane-change-maneuvers/)

### 4.3　Lambert 与跨天体转移

**自行实现**　原版可提供两端状态、天体参数和机动节点。未在本次筛选的公开接口中找到可直接完成整个任务的 Lambert 搜索器。建议把单次边值求解与外层日期搜索拆开。参考 [Izzo 论文](https://arxiv.org/abs/1403.2705) 及 [MechJeb 变轨计算](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/OrbitalManeuverCalculator.cs)。

1. 取出发 UT t₀ 与到达 UT t₁，要求 t₁>t₀。把本船出发状态 (r₀,v₀) 与目标到达状态 (r₁,v₁) 转入同一中心惯性系。
2. 用 r₀、r₁、飞行时间和 μ 求出转移速度 w₀、w₁。枚举可行的顺逆行、转移弧、多圈数与分支，去重。近共线和接近 180° 时用指定轨道法向消除歧义。时间不足的多圈分支应返回无解。
3. 交会任务计算 `Δv出=w₀−v₀`、`Δv到=v₁−w₁`。飞掠任务保留到达相对速度，不默认把它当制动消耗。先剔除碰撞、危险近心点、超燃料或超推力解，再输出低 Δv、短时间和折中方案。
4. 从 r₀、w₀ 独立正向传播到 t₁，报告位置、速度残差和收敛原因。先用粗时间网格定候选区，再细化多个局部极小值。时间预算耗尽时返回“只覆盖了部分窗口”。
5. 跨天体引力边界时按各自天体分段。行星间先做共同主星下的转移，计算两端相对行星的超额速度 v∞。再从停泊轨道求离轨、SOI 穿越、到达近心点和捕获。行星公转速度差不能直接填入停泊轨道节点。用原版新段回算到达高度，迭代修正出发 UT 和三轴 Δv。

**量级检查**　给定离轨天体的 μ、双曲超额速率 v∞、近心半径 rₚ，双曲线近心速率为 `√(v∞²+2μ/rₚ)`。若原来处于同半径圆轨道且恰能同向切向点火，可减去 `√(μ/rₚ)` 估算离轨 Δv。存在偏角时须求矢量差，有限 SOI 与有限推力还要再次修正。

### 4.4　从世界轴向 Δv 到机动节点

`ManeuverNode.DeltaV` 的三个分量使用节点基底。参考 [MechJeb 转换函数](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/OrbitExtensions.cs#L419-L422) 与 [节点写入流程](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/VesselExtensions.cs#L228-L255)。[ReadOnly.NodeComponents](ReadOnly.cs) 仅计算分量。给定点火前轨道、世界轴向 Δv 和点火时刻，用以下定义避免符号歧义：

```text
r = orbit.getRelativePositionAtUT(ut).xzy
p = unit(orbit.getOrbitalVelocityAtUT(ut).xzy)
x = unit(r − p (p·r))                  垂直于顺行方向的向外分量
y = unit(orbit.GetOrbitNormal().xzy)    采用上述适配器的节点符号
node = (Δv·x, Δv·y, Δv·p)
```

在椭圆轨道的普通位置，速度不一定垂直于地心半径。直接把径向单位向量塞进基底会串轴。输入已按世界轴向提供时不要再次交换。

**会修改游戏**　预览阶段只输出计划。用户执行阶段再获取 `v.patchedConicSolver`，复核 UT、权限、目标及上游节点。使用 `AddManeuverNode(ut)` 新建节点，经 `OnGizmoUpdated(nodeDV,ut)` 提交，按需要 `UpdateFlightPlan()`。等新轨道段有效后，用 `node.GetBurnVector(点火前轨道)` 和 `node.nextPatch` 检查方向、大小及到达状态。若失败，仅调用 `RemoveManeuverNode(本次节点)` 回滚本次创建项。不要清除其他节点或在预测循环里反复写节点。添加节点本身不会点火。

**验证门槛**　在隔离存档对三个节点轴分别做正负单位脉冲，比较回读与预期方向。再在远离拱点的偏心轨道重复。节点上游存在另一机动时必须取对应的点火前段。插件已在径向速度约 −11.11 m/s 的偏心轨道上完成六向单位脉冲回读，见[保护测试](../Records/NodeGuards.log)。

### 4.5　长时间点火与误差预算

先用 `a≈T有效/m` 估算点火时间。T有效 为各发动机沿目标方向的推力投影，不能用全船总推力标量替代。恒定比冲 Isp 和推力条件下，`ve=Isp·9.80665`，`m末=m初 exp(−|Δv|/ve)`，`t燃=(m初−m末)ve/T`。T 与 m 分别用 kN 和 t 时单位相容。实际推力还受油门、点火延迟、压力、进气、资源和分级影响。

若点火期间姿态、引力或质量明显变化，采用分段积分。无大气单中心基本模型为 `dr/dt=v`、`dv/dt=−μr/|r|³+T向量/m`、`dm/dt=−T标量/ve`。多个比冲时逐台求质量流率。按推力开关、关机、SOI、触地和大气边界分段重启积分。点火中点对准节点只作初猜，优化开机时刻、时长和推力方向，使进入下一段后的轨道误差满足任务要求。

### 4.6　青岚转移插件的实现

**在游戏里使用**　进入飞行场景，Alt+F8 或地图左侧「青岚转移」打开面板。详见[操作说明](../Transfer.md)。可预览圆化、同中心伴飞、子天体捕获、同级天体转移。选择「校验并创建双节点」后才访问原版节点写入接口。跨天体多圈按钮会提示额外的零推力点。可手动点火，或按第 4.10 节启用自动执行。

| 层 | 可直接调用的游戏接口 | 本项目实现 |
|---|---|---|
| 输入 | `FlightGlobals.ActiveVessel`、`FlightGlobals.fetch.VesselTarget`、`Planetarium.GetUniversalTime()` | [OrbitPanel.cs](../Source/OrbitPanel.cs) 按帧推进枚举器，目标或本船变化后使计划失效 |
| 预报 | `Orbit.getRelativePositionAtUT`、`getOrbitalVelocityAtUT`、`UpdateFromStateVectors` | [TransferSearch.cs](../Source/TransferSearch.cs) 选时、分支筛选、实际经过的拱点检查、相位间隔和目标捕获 |
| 数值 | 天体 `gravParameter`、`Radius`、`atmosphereDepth`、`sphereOfInfluence` | [TransferMath.cs](../Source/TransferMath.cs) 切向变轨、Lambert、燃烧时长和圆轨道标称成本 |
| 跨引力边界 | `Orbit` 传播本地段和天体中心段 | [Ejection.cs](../Source/Ejection.cs) 停泊轨道离轨、有限 SOI 出口匹配、重算抵达瞄准点 |
| 提交 | `AddManeuverNode`、`DeltaV`、`UpdateFlightPlan`、`nextPatch`、`RemoveSelf` | [TransferNodes.cs](../Source/TransferNodes.cs) 坐标投影、回读、按对象身份撤销，失败回滚 |

**统一约定**　插件使用 Orbit 原生轴、米、秒、m/s 和绝对 UT。第 4.4 节使用世界轴，位置、速度、法线和 Δv 同时置换坐标后点积不变。不要只置换其中一项。转移弧由同一中心坐标系两端定义。跨 SOI 时，在同一个 UT 加减天体的中心位置和公转速度。只对独立构造的 Orbit 试算，未对活动轨道调用状态写入。

**调用顺序**　下列类型除数学核心外为插件程序集内部实现。`Search` 是一次性对象，目标传 null 表示按高度变轨。第二个参数为实际选中的游戏目标时由层级关系判断模式。构造与枚举必须在 Unity 主线程进行。

```csharp
var s = new QingLan.Transfers.Search(vessel, target, 100, 180, 1, 0);
var steps = s.Run().GetEnumerator();
// 每帧在预算内推进 MoveNext，返回 false 后读取 s.Options。
// 用户确认后由同一个 NodeSet 负责 Create(s, chosen) 和 Undo()。
```

### 4.7　大转角、多圈与转移窗口

本机问题可拆成三个独立环节。几何接近共线会使转移平面不稳定，固定时间采样可能漏掉窄窗口，游戏的可视轨道段也可能尚未覆盖遭遇时刻。最后一项在 Eve 试验中可复现。任一现象都不足以断定原版存在固定的曲率上限。

1. **指定时刻求弧。** 参考 [Izzo 的 Lambert 参数化](https://arxiv.org/abs/1403.2705)。令 a、b 为两端半径，u、v 为对应单位向量，c 为弦长，s=(a+b+c)/2。采用 λ=±√(ab)‖u+v‖/(2s) 避免接近反向时计算 1−c/s 的消减误差。近 180° 时用出发轨道法线确定平面。同向且共线的退化输入跳过，尝试邻近时间。这里的 a、b 只在本公式中表示半径。
2. **寻找全部允许分支。** 正反两个角方向分别求解。无额外圈数时沿单调时间函数求根。多圈时先二分找到最小飞行时间，再分左右支二分求根。接近抛物线极限时改用级数。最多额外两圈，同一组端点和时长最多返回 10 个分支。只把弧上实际到达的拱点计入高度约束。
3. **搜索出发时间和航程。** 参考 [Transfer Window Planner](https://github.com/TriggerAu/TransferWindowPlanner) 与 [Alex Moon 的窗口工具](https://github.com/alexmoon/ksp)。自动范围参考会合周期 1/|1/P₁−1/P₂|。最多搜索 16 个本船周期，行星间自动范围最多 5 个出发天体周期。手动可设 1、3、12 个周期。以半椭圆时间 H 为尺度，航程范围为 0.16H 至 (1.9+2M)H，M 为允许额外圈数。网格后局部细化 15 轮。
4. **排序和复核。** 分数为两次 Δv 总量加 w·v圆·(到达 UT−最早出发 UT)/(H+窗口长度)，w 分别取 0、0.18、0.85。先按理想端点成本选种子，再精化真实停泊轨道与捕获。窄窗口若无法匹配，分别扰动出发时间和航程，试 ±0.2%、±0.8%、±2% 的相应尺度。行星间仍无解则保留估算，禁止写入。排序是有限搜索偏好，精化后可能变序。
5. **时间边界。** 未激活的目标可能具有 INITIAL、EndUT=0、无下一段的组合。此时以当前轨道作二体外推。FINAL 的结束时间也可能只表示显示范围。若已声明切换或机动，则不得在该段跨边界外推。未载入目标未来的其他操作无法事先保证。

### 4.8　停泊轨道、逃逸与捕获

**先粗算**　两端各减去对应天体的公转速度，获得所需的相对速度。按圆形停泊轨道估算 Δv = √(2μ/r+v∞²) − √(μ/r)。出发半径初取停泊轨道半长轴。这一标量忽略轨道面、相位和有限 SOI，不能直接用作节点顺行量。见[双曲线速度关系](https://orbital-mechanics.space/the-orbit-equation/hyperbolic-trajectories/)。

**再匹配实际出口**　取出发径向单位向量 x，渐近速度方向 d，u=|v∞|，c=x·d，s=|x×d|。令 y=(d−cx)/s。由偏心率向量关系得到初始横向速度 vₜ=(us+√(u²s²+4μ(1−c)/r))/2，径向速度 vᵣ=uc+μs/(rvₜ)。出发速度为 xvᵣ+yvₜ。跳过退化方向与不安全的内向弧。在附近一个停泊周期内取样并细化，选择实际点火量较小的时刻。

把本地双曲线传播到 |r|=SOI 的出口。叠加出发天体状态，从这个位置重新解共同中心下的 Lambert 弧。以所需速度与实际出口速度之差修正渐近矢量，联合到达瞄准点最多迭代 42 次。提交行星间节点前固定出发 UT，基于最新停泊轨道再做一次匹配。

**到达瞄准**　沿入射速度与目标轨道法线的叉积方向偏移目标点，以 b≈√(rₚ²+2μrₚ/v∞²) 初始化搜索尺度。尝试两侧瞄准，二分找到进入目标 SOI 的时刻，减去目标状态。由 h=|r×v|、ε=|v|²/2−μ/|r|、e=√(1+2εh²/μ²) 求 rₚ=h²/[μ(1+e)]。用[双曲开普勒时间关系](https://orbital-mechanics.space/time-since-periapsis-and-keplers-equation/hyperbolic-trajectories/)求抵达近地点时刻。仅接受有效入射双曲段。对实际轨道段再次求 r·v=0，从该点速度改为切向圆速度。

**原版分段**　Eve 案例中，原版的日心 FINAL 段只显示约一圈，预计遭遇在该段起点后约 1.54 圈。在跨天体多圈方案中，若目标仍在下一圈且当前段标为 FINAL，则按剩余时长分段加入零脉冲节点，数量不超过方案额外圈数。在副本中原版随即给出 ENCOUNTER。若出现其他天体遭遇、轨道段不足或验证失败，撤回本次新增节点。此方法只延长原版预报，不会消除传播和操纵误差。

### 4.9　隔离副本验证与限制

**记录**　KSP 1.12.5.3190，存档副本，大型空间站初始半长轴约 1,022,331 m，偏心率约 0.00726。以同一载具比较 10 个任务，每个任务 3 个方案。每次创建、读回并撤销节点，最终节点数为零。详情见[本轮日志](../Records/Transfers.log)、[保护测试](../Records/NodeGuards.log)及[较早的一轮](../Records/TransferBaseline.log)。

| 任务 | 选定方案或条件 | 原版回读 |
|---|---|---|
| Kerbin 降至 150 km | 远地点出发，145.033 + 164.322 m/s | 圆化海拔 150000.000 m |
| j20 中继卫星 | 额外 1 圈，205.912 + 288.441 m/s | 相距约 1000 m，惯性相对速度 3.338 m/s |
| Mun、Minmus | 捕获 100 km | 各 3 个方案通过 |
| Duna | 等待 25 秒再提交，100 km | 3 个方案的高度误差 1.693、1.396、1.972 m |
| Eve | 省燃料方案，日心额外 1 圈 | 有 1 个零推力点，100 km 捕获误差 0.116 m |
| Moho、Dres、Eeloo、Jool | Jool 300 km，其他 100 km | 各 3 个方案通过 |

日志里 `err_m` 是同中心终点与计划位置的距离，跨天体则为捕获高度绝对误差。`residual_mps` 对比预定终点速度，`rel_mps` 才是相对真实目标的速度。30 项中最大 `err_m` 为 1.971707 m。当前提交门限为同中心 50 m、捕获高度 500 m、节点速度回读 0.05 m/s。门限是项目设定，非原版保证。转移预览不包含全过程避碰、有限推力和后续自主修正。没有实飞这 30 条轨迹，也未人工逐项验证鼠标和键盘交互。

[17 项转移检查](../Tests/TransferChecks.cs)以独立通用变量传播器复核返回弧的终点，参考 [JPL 两体传播](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/C/cspice/prop2b_c.html)及 [poliastro 的公开数值例题](https://github.com/poliastro/poliastro/blob/main/tests/test_iod.py)。在游戏根目录运行 `./QingLan/Build.ps1` 编译插件并执行飞翼和转移检查。测试驱动以文本保留，未编入发布 DLL。参考公开公式、公开样例和接口用法独立编写，未打包第三方模组实现。

### 4.10　有限推力、自动点火与修正

**实飞记录**　[交互式飞行报告](../Records/Flight160.html) · [1,426 条遥测](../Records/Flight160.csv) · [点火与中止日志](../Records/Flight160.log) · [面板接通检查](../Records/FlightPanel.log) · [实飞后 29 个节点方案回读](../Records/PostFlightNodes.log)。

**地面发射与弹射窗口**　见[联合窗口计算器](../Flyby/README.md)和[飞掠方法及论文](../Flyby/Research.md)。独立工具通过上升耗时、惯性转角、发射场自转和停泊轨道相位求起飞时间。当前仅规划与分段预报，未接入自动执行器。

**杜纳星实飞**　[北斗1号星际转移记录](../Records/DunaFlight.md)覆盖 Kerbin、太阳和 Duna 三个引力范围。出发前加满原装油箱，目标 100 km。离开 Kerbin 后预报近点高 1,047.20 m，中途修正后预报高 0.036 m。捕获制动实际关机后近点低 1.94 m、远点高 1.86 m。一圈后最大偏差约 1.94 m。

**坎月转移实飞**　[北斗1号跨天体报告](../Records/MunFlight.md)记录了从 Kerbin 高轨出发至 Mun 30 km 圆轨道的完整飞行。前两次运行分别在微小修正求解、进入目标引力范围时中止。修正后飞控完成了出发、中途修正和坎月捕获。原版在进入目标天体引力范围时会清空天体目标。本次仅在出发节点已执行、阶段为捕获且中心天体与任务目标一致时接受空目标。关机后近远点相对目标分别偏差 −0.095 m 和 +1.133 m。

**中轴火箭对照**　[北斗1号实飞及遥测](../Records/Precision.md)记录了 140 km 圆化试验。同一出发时刻，近远点最大绝对高度误差由 2.778 m 降至 0.112 m。出发时刻推迟半个物理步后复测为 0.116 m。这两次出发峰值推力均为 60 kN，圆化峰值约 5.804 kN。结果仅适用于本次同中心试验。

**早期偏心构型试飞**　在隔离副本使用 j20 中继卫星。最初满推试烧触发偏航保护，随后测得推力线偏离重心约 0.13 m。按剩余控制力矩限推后，先试烧至约 120 km 和 140 km 远地点。完整任务从 82.67 × 139.99 km 起飞，使用游戏实际发动机、姿控和资源消耗，滑行用原版时间加速。轨道由物理演化得到，未直接写入实际状态矢量。首段指令持续 41.50 s，中途修正计划量 0.03863 m/s，制动指令持续 58.90 s。修正使到达时刻的预报位置偏差从 26.682 m 降至 0.882 m。关机后 160 km 圆轨道近远点高度分别偏差 −3.334 m、+1.373 m。

1. [有限推力积分](../Source/FiniteBurn.cs) 用加速度加权的时间重心初始化提前量。令 x=Δv/ve，τ=m₀ve/T，提前量为 τ[1−(1−exp(−x))/x]。采用 48 步四阶 Runge–Kutta 积分，最多迭代 9 次，对准终端速度并校正沿推力方向的位置误差。横向残差另行报告。对于时长不超过 0.02 s 且 Δv 不超过 0.1 m/s 的微小点火，若预测位置误差小于 1 mm，允许跳过对时间偏移量的收敛要求，速度误差仍须小于 0.00001 m/s。该处理避免用极小的速度增量去除数值舍入误差而放大时间偏差。真空、恒定推力上限、单级、点火弧局部角尺度不超过 0.65 rad。参见[火箭方程](https://orbital-mechanics.space/propulsion/ideal-rocket-equation/)。
2. [姿态与油门](../Source/BurnControl.cs) 用反作用轮估算可用角加速度，根据方向偏差和角速度控制三个轴。[精细控制](../Source/PrecisionGuidance.cs) 用各推力点相对质心的合力矩估算配平所需的轮组扭矩，占用比例上限为 68%。规划时再给力矩估计留 5% 裕量。轴对称火箭在出发段可用到玩家设定的全部推力。全程执行的末次圆化按初始加速度 2 m/s² 尝试放缓，额外节流最多把预计时长拉到 30 秒。原本更长的燃烧仍按可用推力执行。伴飞匹配和单节点不使用这一额外限制。点火首帧按覆盖时长给油，最后约 12 秒预测关机速度，用小角度修正横向残差。圆化时依据预测位置求当地圆轨道速度。每个物理步按当时加速度计算，最多给出剩余轴向 Δv 的 55%，轴向需求不超过 0.000025 m/s 时关机。该阈值只控制关机时机，实际速度矢量误差和近远点误差由遥测另行评估。切换物理参考系时，按 Planetarium.right 的变化旋转缓存向量。低轨试验中固定 UT 位置读数在 3 秒内旋转约 595 m，不做该处理会误判偏差。
3. [执行流程](../Source/OrbitExecutor.cs) 支持单节点和全程。全程在转移段约 48% 处重解抵达同一瞄准点的 Lambert 弧，选择速度改变量最小的可行分支。所需修正小于 0.00010 m/s 或预报位置偏差小于 0.10 m 时跳过该次点火。超过 min(40, max(2, 0.12·首段 Δv)) m/s 则中止。圆化按实际到达速度和半径重算。自动加速默认关闭。执行流程参考 [MechJeb Node Executor](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/MechJebModuleNodeExecutor.cs)。
4. [执行面板](../Source/ExecutionPanel.cs) 明确区分原版首节点和青岚整组节点。首次加油时，整组节点移出原版规划器，执行状态只存在内存。切船、改目标、中途读档后请重新规划。单节点测试另做 2 m/s 顺行点火，速度残差 0.00147 m/s，远地点误差 −2.08 m。中止测试验证了油门归零、质量未变、万向节恢复、节点保留。
5. [独立数值检查](../Tests/BurnChecks.cs) 对照高分辨率积分，检查质量流量、点火重心、微小脉冲、三种方向与幅度、拒绝无推力和超长点火。补偿无法消除所有横向位置偏差。自动执行已在单机环境验证同中心升轨、Kerbin 至 Mun 和 Kerbin 至 Duna 的捕获。未手工测试键鼠交互、联机或多级点火。

## 05　交会与最近接近搜索

### 5.1　诊断“轨道弯得太厉害，算不出交会”

| 可观察现象 | 先核对 | 可执行的改进 |
|---|---|---|
| 图上没有接近标志 | 当前目标类型、标记开关、是否同中心 | 直接打印双船同刻距离曲线，与地图标志对照 |
| 路径在第几段后消失 | 预测段上限、下游节点、EndUT | 标明最后可信 UT。段数上限不等于预测圈数 |
| 近心点或高速飞掠漏检 | 采样间隔是否大于遭遇持续时间 | 近心点、SOI 附近和高速段加密，括住极值后精求 |
| 两轨道画面相交但两船错过 | 到达时间、相位、法向差 | 做时间域搜索，比较到达相对速度 |
| 遭遇在连续帧闪烁 | 候选根排序、SOI 切触、上游节点变化 | 保存多个候选和残差，对显示做迟滞，物理状态按实际穿越更新 |

本机 [settings.cfg](../../settings.cfg) 第 43、44、50 行分别是 `CONIC_PATCH_LIMIT=3`、`ALWAYS_SHOW_TARGET_APPROACH_MARKERS=False` 和 `LEGACY_ORBIT_TARGETING=False`。这些设置能帮助复现实验，不能据此断言某次缺失一定由显示、曲率或求根精度导致。没有修改设置。

### 5.2　原版提供的候选与委托

本机 `PatchedConics` 的遭遇检查涉及径向范围、`Orbit.FindClosestPoints`、`PatchedConics.GetClosestApproach`、`Orbit.SolveClosestApproach`、`PatchedConics.EncountersBody` 与 `Orbit.SolveSOI`。这些名称中有可替换的静态委托字段，完整的 `Invoke` 参数见接口清单。`ref UT`、迭代计数和输出轨道可能被写回。不得将这组天体遭遇逻辑直接当作两艘飞船的自动交会程序。

- **几何最近距离 MOID** 允许两条轨道取不同相位，适合作为候选或排除条件。若两条轨道完全重合且两船相差半圈，MOID 为零，两船却不会靠等待相遇。
- **同时刻最近距离 TCA** 固定同一 UT，决定两船真正的接近时刻。计算结果需要同时给出距离与相对速度。
- **进入 SOI** 需要求解与天体距离等于边界半径的时刻。最近距离小于半径，且起点在外时，应向前回找入口，再向后找出口。擦边相切不能仅凭符号变化识别。

[PatchedConicFixes 的实现说明和已知限制](https://github.com/lamont-granquist/PatchedConicFixes) 讨论了多候选、根区间和几乎同轨的退化情形。项目提供的是社区改进方案。本机未安装该模组。建议先并列比较结果，不全局替换委托。

### 5.3　时间域搜索的可实现步骤

定义 `Δr=r目标−r本船`，`Δv=v目标−v本船`，都处于同一 UT、相同惯性轴向、同一原点。令 `D²=Δr·Δr`，则 `g(t)=Δr·Δv=½ dD²/dt`。g 从负变正代表由接近转为远离。

1. 为每个共同有效轨道段设置有限搜索窗，把窗首、窗尾、机动两侧和轨道段交界都加入候选。遇到不同中心先转换或返回“不支持该段”。
2. 初扫使用局部时间尺度，例如 `|r|/|v|`、`√(|r|³/μ)` 和 `|Δr|/|Δv|` 的一小部分。零速项跳过，设最小、最大步长和调用预算。额外采样近心点，并在三点距离出现谷底、符号含糊或步长过宽时二分细化。启发式采样可能漏根。
3. 每个负到正的独立区间交给 `ReadOnly.ClosestInBracket`。它调用 `MathCore.RefineMinimum` 做二分。端点恰好为根、全程等距、多根区间、无效值和超限由外层处理。返回 false 表示本区间未得到可靠解。
4. 对窄谷或近平坦区间补做 D² 的有界最小化。SOI 另取 `F(t)=D²−Rsoi²`，在每个极小值两侧找边界根。若接近相切，输出不确定度。不能把最小距离时刻当成入界时刻。
5. 结果按 UT 去重，同时保留首次可达、最小距离、最低相对速度三类候选。将最大扫描步长减半重新计算。候选数量或排序改变时降低置信等级。时间误差按 `ε位置/max(|Δv|,速度下限)` 估量，再结合加速度和模型误差设置上限。

```csharp
// a、b 是同一中心、已选定的两个有效轨道段。lo、hi 只夹住一个极小值。
double ut, metres, metresPerSecond;
bool solved = ReadOnly.ClosestInBracket(a,b,lo,hi,0.01,
    out ut,out metres,out metresPerSecond);
```

**独立校核**　普通滑行段优先由 KSP 传播。近抛物线和高偏心率可另实现通用变量法，比较位置、速度、比机械能和角动量守恒。不要用固定小步长积分替代所有二体弧。参考 [JPL 的二体传播接口](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/C/cspice/prop2b_c.html)。

### 5.4　从最近点到可制动交会

先消除必要的轨道面差异或与抬升、降轨合并。落后时降低调相轨道可缩短周期。领先时提高轨道可延长周期。低轨方案要检验大气、地形、下一次近心点和剩余燃料。选择会合窗口后将转移终点放在目标外的等待点，计算到达速度匹配所需的 Δv，提前制动。即使距离很小，制动余量不足也应判为飞掠。

远程显示可用目标 RTN 基底。在统一的右手数学系里取 `R=unit(r)`、`N=unit(r×v)`、`T=N×R`。以目标为原点时，相对位置改用本船减目标。旋转坐标中的相对速度需先扣除 `ω框架×Δr` 再投影。二体 RTN 的角速度为 `(r×v)/|r|²`。近圆、小间距、短时可用线性相对运动近似。偏心轨道或长时交会优先传播两条真实轨道。[相对运动参考](https://orbital-mechanics.space/reference/relative-motion/) · [MechJeb 交会流程](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/MechJebModuleRendezvousAutopilot.cs)

## 06　近距离导航与对接

### 6.1　先确认对接对象

`FlightGlobals.fetch.VesselTarget` 返回 `ITargetable`。检查它能否转换为 `ModuleDockingNode`。若只选了飞船，允许交会与速度匹配，禁止猜测最终对接口。本船也要显式选口，特别是空间站有多个口或组合件有多个模块时。`GetReferenceTransformPart()` 可辅助查找，不能独自确认具体端口。

| 要读的量 | 入口 | 陷阱 |
|---|---|---|
| 所属载具、质心轨道 | `GetVessel()`、`GetOrbit()` | 两口属于同船时禁止继续追踪。目标为天体时切换任务 |
| 口面位置、法线 | `nodeTransform.position`、`GetFwdVector()` | 使用对接口本身，不要把驾驶舱的 up 当作口面法线 |
| 兼容性 | `nodeType`、`gendered`、`genderFemale`、`snapRotation`、`snapOffset` | 还有遮盖、部署、占用、锁定和模组限制。字段预筛不能保证成功 |
| 捕获状态 | `acquireRange`、`captureRange`、`state`、`IsDisabled`、`otherNode` | 读取各口配置，不把某个固定距离或单一状态字符串当作成功判据 |
| 部件速度 | `part.rb.GetPointVelocity(世界坐标点)` | 需双方均加载、未打包、非运动学刚体。已包含该刚体的转动贡献 |
| 推进能力 | `ModuleRCS` 的 `thrusterTransforms`、`thrusterPower`、`useZaxis`、`enableX/Y/Z`、`rcsEnabled` | `ModuleRCSFX` 继承 ModuleRCS。检查资源、轴开关和推力限制，实际减速度靠脉冲测量 |

[对接口 API](https://kspmoddinglibs.github.io/KSPDocsSite/class_module_docking_node.html) · [Unity GetPointVelocity](https://docs.unity3d.com/2019.4/Documentation/ScriptReference/Rigidbody.GetPointVelocity.html) · [MechJeb 对接控制流程](https://github.com/MuMech/MechJeb2/blob/dev/MechJeb2/MechJebModuleDockingAutopilot.cs)

### 6.2　端口误差与闭合速度

以下使用**本船口 A 减目标口 B**。n 为 B 的向外单位法线，f 为 A 的向外单位法线，d 为端口位置差。两口相向时 f≈−n。适用于两个端口均处于同一个局部物理场景，目标端口固定在其刚体上。

```text
d  = pA − pB                         z = d·n                 正值位于目标口前方
e⊥ = d − z n                         横向偏差 = |e⊥|
u  = vA点 − vB点 − ωB × d            目标口随动系中的相对速度，仍按世界轴向表达
vc = −u·n                            正值表示靠近
u⊥ = u − (u·n)n                      横向速度
θ  = acos(clamp(f·(−n),−1,1))       口面法线夹角
```

`ReadOnly.PortErrors` 演示 z、横向偏差、vc 和角度的获取。`GetPointVelocity` 之后不要重复加本口的 `ω×r`。上式中的 `−ωB×d` 来自目标坐标架自身转动。若使用可转动机械臂，端口方向可能相对部件运动，应由端口姿态差分校核角速度。世界原点重定位或时间跳变时清空差分历史。

**符号自检**　取 n=(0,0,1)，d=(0.3,0.4,10)，u=(0,0,−0.2)，f=−n。应得到 z=10 m、横偏 0.5 m、接近速度 +0.2 m/s、夹角 0°。如果 d 与 n 点积为负，应先绕出目标结构，再从前方接近。即使 θ=0，滚转键位也可能错位。需要绕 n 比较双方基准轴在口面上的有符号角，并处理允许的对称角。

### 6.3　制动与控制分配

测量正负三轴的**可用**加速度，按质量、资源和姿态更新。把喷口朝向换算为作用在飞船上的力，先用正负短脉冲与实测速度变化核对。不要假设 `FlightCtrlState.X/Y/Z` 与目标口坐标逐项同号。若只写入上述三轴，喷口分配仍由游戏完成。存在明显平移与旋转耦合时，可通过实测建立输入到线加速度、角加速度的响应矩阵，再做带饱和限制的解算。

设 c=max(0,vc)，可用反向制动加速度下界 a>0，控制总延迟 τ，保留距离 b。假设延迟期间闭合速度不变，之后可保持这一减速度。

```text
d停 = c τ + c²/(2a) + b
c限 = √[(a τ)² + 2a max(0,z−b)] − a τ
```

例如 c=1 m/s、a=0.25 m/s²、τ=0.4 s、b=1 m，至少需 3.4 m。若只剩 3 m，应立刻制动。该式只覆盖轴向匀减速，目标继续加速、喷口被遮挡或姿态控制抢占资源时要重新估计。b 是当前等待点的余量，进入捕获前另按端口几何重设。无反推能力时不可继续自动推进。

### 6.4　建议的控制状态机

| 阶段 | 控制目标 | 进入下一步前的检查 |
|---|---|---|
| 远程交会 | 共同中心与目标身份正确，抵达等待点 | 制动资源充足，接近预测有解 |
| 速度匹配 | 消除大部分质心相对速度 | 双方进入物理加载范围，位置速度连续 |
| 选择端口 | 确认双方端口、兼容性与空闲状态 | 两口有效，轴向方向通过符号自检 |
| 外侧等待 | 在目标口前方建立等待点 | 进近通道不穿越目标船体、太阳翼或机械臂 |
| 对准 | 压低横向、角度、滚转和相对角速度误差 | 误差连续多帧在门限内，制动距离有余量 |
| 轴向接近 | 按剩余距离限制速度，横向超限就停止推进 | 捕获状态变化或进入退避条件 |
| 捕获与确认 | 释放推进轴，避免与磁吸争抢控制 | 事件后重新查询两口与新载具的关系，确认真实连接 |
| 中止 | 人工接管、权限丢失、目标切换、时间跳变或推力不足 | 解除写入。仅在控制有效且退路确认无障碍时自动后退 |

门限应按口径、船体包围体、相对角速度和实测制动时间标定。磁吸距离不是安全等待距离。使用 `GameEvents.onPartCouple` 过滤目标零件，结合 `otherNode` 与载具合并状态确认成功。释放输入时只停止本模块对相应轴的写入，不抹掉飞行员的当帧输入。

## 07　后续开发与验收

### 7.1　建议的模块边界

| 顺序 | 可独立交付的模块 | 输入 → 输出 | 通过条件 |
|---|---|---|---|
| 1 | 只读遥测与坐标检查 | UT、源对象 → 带坐标标记的数值快照 | 切船、换控制点、读档后无旧对象残留 |
| 2 | 轨道段与近遇搜索 | 两份轨道计划、时间窗 → 最近点列表 | 首次、最近、最低相对速度分别可查，漏段明确标注 |
| 3 | 转移预览 | 起点、终点、约束 → 两端 Δv 与残差 | 通过霍曼基线、倾角和近抛物线测试，再接节点写入 |
| 4 | 对接仪表 | 两口状态 → 偏差、速度、制动距离 | 轴向符号和旋转目标用例通过，仍保持只读 |
| 5 | 受控执行 | 核准计划、载具能力 → 舵、油门或 RCS | 可随时中断，资源不足不推进，目标变化立即失效 |
| 并行 | 飞翼舵效辨识 | 逐帧实际角与受力 → 增益表和可信范围 | 左右响应、不同动压和起落架状态分开验证 |

建议每条求解结果保留生成 UT、适用起止 UT、参考天体、坐标约定、源载具与目标标识、候选分支、残差、迭代数、状态和退出原因。明确区分“无可行方案”“输入无效”“超出预测范围”“预算用尽”“未收敛”。上一次的有效方案不能作为本次失败后的默认执行指令。

### 7.2　回归用例与现状

| 用例 | 验收依据 | 本次状态 |
|---|---|---|
| 本机程序集引用 | [ReadOnly.cs](ReadOnly.cs) 的四个方法按真实类型、方法和引用编译 | 已编译，未在游戏调用 |
| 数学检查 | 变轨量、时间和相位、降轨符号、动压、直线飞掠、拒绝极大值/平坦/无效/端点、制动与零制动力 | [11 项检查](Checks.cs) 离线通过 |
| QL-01 短脉冲 | 机头与航迹分离、左右舵反馈、时刻对齐 | 复核了历史 CSV，未新试飞 |
| 同轨半圈、轨道相交不同步 | 全程等距或无实际近遇，不能误报为可对接 | 待仿真 |
| 偏心轨道、擦过 SOI、同窗多极小 | 加密后候选收敛，边界无丢失或重复 | 待与 KSP 对照 |
| 节点方向、跨中心转移、长点火 | 读回点火向量，报告末端误差，保留原节点 | 六向与 30 个节点方案已验证。另有同中心实飞记录，见第 4.10 节 |
| 静止口、旋转目标、错侧接近、RCS 失效 | 端口误差正确，禁止危险推进 | 待游戏验证 |

### 7.3　复查方法与来源

在游戏根目录使用 PowerShell 7。`Extract.ps1` 仅读取程序集元数据并刷新本目录 API.txt。`Verify.ps1` 调用本机 .NET Framework 编译器，以临时目录编译样例并运行纯数学检查。二者均不安装插件，不访问存档。网页版内嵌了本次接口和代码快照，若修改了 Markdown、API.txt 或样例，可用 Python 与 markdown-it-py 重建。

```powershell
./QingLan/Handbook/Extract.ps1
./QingLan/Handbook/Verify.ps1
python ./QingLan/Handbook/render.py
```

| 材料 | 核对内容 |
|---|---|
| [Assembly-CSharp.dll](../../KSP_x64_Data/Managed/Assembly-CSharp.dll) | 本机公开签名、委托类型和部分调用点。SHA-256 前 16 位 `D9E42483F25EE80A` |
| [Physics.cfg](../../Physics.cfg) | 本机气动倍率、迎角和马赫曲线。SHA-256 前 16 位 `6FFA24974CBB2077` |
| [青岚说明](../README.md)、[QL-01 CSV](../Records/QL-01.csv)、[插件源码](../Source/) | 识别条件、历史试飞状态、控制限制与实际计算 |
| [KSP API 索引](https://kspmoddinglibs.github.io/KSPDocsSite/) · [PatchedConics](https://kspmoddinglibs.github.io/KSPDocsSite/class_patched_conics.html) · [PatchedConicSolver](https://kspmoddinglibs.github.io/KSPDocsSite/class_patched_conic_solver.html) | 查类和成员。文档与本机不一致时核对本机类型和运行行为 |
| [JPL](https://naif.jpl.nasa.gov/pub/naif/toolkit_docs/C/cspice/prop2b_c.html) · [Lambert](https://arxiv.org/abs/1403.2705) · [MechJeb](https://github.com/MuMech/MechJeb2) · [PatchedConicFixes](https://github.com/lamont-granquist/PatchedConicFixes) | 数学与实现参考。社区模组的行为不代表未安装该模组时的行为 |

本册针对当前 KSP 1 环境。未验证 FAR、Principia、LunaMultiplayer 联机同步或其他替换物理模型的组合。切换版本时重建清单，并复核单位、轴向、委托和控制回调顺序。示例用于后续开发，放在 Handbook 下，不参与青岚现有插件的日常构建。
