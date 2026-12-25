# zero-off-set-car-v2 — TC264 摄像头循迹车（44cm 白色赛道 + 十字 / 环岛）

基于英飞凌 TC264 与逐飞（SEEKFREE）TC264 开源库的摄像头循迹智能车。
本仓库是队友工程 [`zero-off-set-car`](https://github.com/Fishashore/zero-off-set-car) 的增强版：
保留原有基础控制（10ms 双路速度 PID、舵机 PD、四按键、IPS200 四页显示、IMU 诊断、
安全停车与超时保护），并针对 **44cm 白色赛道** 重写视觉算法、补全 **十字 / 环岛** 元素识别。

> 源码文件为 **GBK** 编码（与 AURIX Development Studio 工程设置一致），Markdown 为 UTF-8。
> 详细接口与引脚说明见 [`code/README.md`](code/README.md)、[`code/USER_GUIDE.md`](code/USER_GUIDE.md)、
> [`code/MODULE_STATUS.md`](code/MODULE_STATUS.md)；这些文档记录的是 v1 基础工程，v2 的改动以本 README 为准。

---

## 当前快照（2026-12-25 16:29:52）

> 这一节描述 `main` 最新提交的状态；下面“v2”及更早文档是历史记录，部分宏/算法已不适用。

- **构建（ADS 1.10.10 / TASKING，Debug）**：0 errors / 0 warnings；ROM **81,700 B**，RAM **72,753 B**，Intel HEX **196,912 B**。该快照已用 AURIX Flasher 烧录并回读校验（Verify Pass）。
- **摄像头**：MT9V03X，188×120 灰度，逐飞默认曝光 512 / 增益 32 / 50fps。识别 ROI 为中央 **164×103 像素**（16,892 / 22,560 ≈ 74.9% 面积），只在 ROI 内统计 Otsu；类间方差并列最大时取区间中点，避免饱和/空档时阈值落到个位数。
- **中线**：以画面中心行中离中心最近的白段作为种子，向上下逐行追踪；保留 40px 行间跳变剔除；有效行中心按 1/4 截尾平均后减去图像中心得到 `ERROR`。`CAR_ELEM_ENABLE=0`，十字/环岛状态机当前关闭，只跑普通循迹。
- **屏幕预览（不参与识别）**：ROI 内 2%~98% 灰阶拉伸 + smoothstep 软曲线 + 轻度水平 unsharp mask；画绿色 ROI 框、黄色左右边界点（实际选中的扫描边界）、白色图像中心线和红色 ERROR 线。**启动后屏幕停止刷新、保留启动前最后一帧**，摄像头采集与识别仍继续运行。
- **起步与速度环**：`CAR_DUTY_LIMIT=5000`（50%）；起步 2500 占空比，每 200ms 加 600，直到两轮速度均 ≥4 counts/10ms 后把 PI 积分预置到与当前输出衔接，再交回速度环；`CAR_STALL_MS=2000`。编码器反向保护需连续 30ms 才触发；`CAR_MOTOR1/2_FORWARD=0,0`，`CAR_ENCODER1/2_SIGN=-1,+1`。
- **实车状态**：**调试中，未完成标定**。视觉阈值、舵机方向/中位、机械安装和带载起步仍需实车验证。

---

## 硬件

- 主控：Infineon AURIX **TC264D**（双核），AURIX Development Studio (ADS) 1.10.10
- 摄像头：逐飞总钻风 **MT9V034**（MT9V03X 驱动，188×120 灰度）
- 屏幕：**IPS200** 2.0 寸 320×240（SPI2）
- 电机：**DRV8701E ×2**（PWM + DIR）
- 舵机：**Futaba S-U400**（50Hz，1520µs 标称中位，1320~1720µs 机械限幅）
- 编码器：两路 1024 线带方向（TIM4 / TIM6）
- IMU：**IMU660RB**（SPI0，仅诊断）
- 赛道：白色 44cm 宽、蓝色地面、无中心线；黑色细条为固定胶带

## v2 新增 / 改动（5 个文件）

| 文件 | 改动 |
|---|---|
| `code/board_config.h` | 默认改为循迹模式 + 允许发车；新增 `CAR_TRACK_*` / `CAR_ELEM_*` / `CAR_CROSS_*` / `CAR_RING_*` 参数块 |
| `code/car_state.h` | 增加 `track_element` 字段（屏幕/调试） |
| `code/car_camera.h` | 定义 `CAR_ELEM_*`，声明 `car_camera_element_name()` |
| `code/car_camera.c` | 重写视觉：自适应行宽参考 + 胶带暗缝合并 + 十字/环岛状态机 |
| `code/car_screen.c` | 摄像头页底部增加 `ELEM:NONE/CROSS/RING-L/RING-R` 显示 |

### 视觉算法（`car_camera.c`）

1. **扫描加密、扩大纵向范围**：底部 `H-15` → `H/3`，步长 4px（原底部→`H/2`、步长 8），更早看到远处元素；
2. **每行自适应阈值**：该行最暗/最亮灰度中点；灰度差不足 `CAR_TRACK_MIN_CONTRAST` 丢弃该行；
3. **黑色接缝补线**：同一条白色段间暗缝 ≤ `CAR_TRACK_GAP_MERGE_PX`（默认 3px）自动跨过，抑制固定胶带造成的假断裂；
4. **中线追踪**：选离上一行中线最近的白色段，逐行向上传递种子；至少 `CAR_TRACK_MIN_ROWS` 行有效才输出误差；
5. **每行学习参考边线**：上电后先学习 `CAR_TRACK_LEARN_FRAMES`（默认 10）个有效帧中“正常直道”的每行白色并集宽度与左右边界，之后滑动平均（仅在本帧无元素线索时更新，防止在元素处带偏）。不写死像素宽度；44cm 只作选型记录（`CAR_TRACK_WIDTH_CM`），换镜头/改安装高度后重新上电学习即可；
6. **元素线索**：行并集宽度 ≥ 参考宽度的 `CAR_TRACK_WIDE_PCT`（默认 140%）才算“变宽”，再按边线相对参考的外扩量（`CAR_TRACK_EXPAND_PX`）判方向：
   - 左右同时外扩且宽度 ≥ `CAR_CROSS_WIDE_PCT`（默认 170%）→ **十字**；
   - 仅左侧外扩 → **左环岛**入口；仅右侧外扩 → **右环岛**入口；
   - 白区贴到图像左右边缘也算该侧已扩出视野。
7. 保留原 VSYNC 门控与独立快照：帧处理慢时主动跳帧，不覆盖未处理帧。

### 元素状态机

```
ELEM_IDLE ──(双边变宽≥CAR_CROSS_MIN_ROWS行，连续确认)──────────────► ELEM_CROSS（误差=0，直行）
ELEM_IDLE ──(仅左/右侧变宽≥CAR_RING_MIN_ROWS行，连续确认)──┐
                                                      ├─► RING_x_ENTER（偏向该侧 CAR_RING_ENTER_FRAMES 帧）
                                                      │        └─► RING_x_INSIDE（正常循迹）
                                                      │              └─► RING_x_EXIT（偏向对侧 CAR_RING_EXIT_FRAMES 帧）
                                                      │                        └─► ELEM_IDLE + 冷却
```

- **十字**：进入后转向误差强制 0；连续 `CAR_CROSS_EXIT_FRAMES` 帧不再满足“双边变宽”且保持 ≥ `CAR_CROSS_MIN_FRAMES` 帧后退出；超过 `CAR_CROSS_MAX_FRAMES` 强制退出。
- **环岛**：入环偏向 → 环内正常循迹 → 环内**对侧**出现变宽（连续 `CAR_RING_EXIT_CONFIRM_FRAMES` 帧）或超时（`CAR_RING_INSIDE_MAX_FRAMES`）→ 出环偏向 → 冷却。
- 方向假设（必须实车核对）：左侧环岛向左入环、向右出环；右侧相反。如不符，改 `car_camera.c` 中环内出口判据与 `camera_element_error()` 的 `CAR_RING_*_EXIT` 符号。
- 保护：连续确认帧、状态超时、出环冷却、连续丢线复位（`CAR_TRACK_LOST_RESET_FRAMES`）。

### 关键参数（`code/board_config.h`，★=最可能先调）

| 宏 | 默认 | 说明 |
|---|---|---|
| `CAR_SCREEN_TEST` | **0** | 1 = 仅屏幕自检（电机/舵机/摄像头不初始化） |
| `CAR_DRIVE_ENABLE` | **1** | 0 = 总是禁止电机输出 |
| `CAR_TRACK_ROW_STEP/TOP/BOTTOM` | 4 / H/3 / H-15 | 扫描行（改 TOP/BOTTOM 后必须 Clean 重编） |
| `CAR_TRACK_MIN_CONTRAST` | 35 | 行内对比度门槛 |
| `CAR_TRACK_MIN_WHITE_PX` | 8 | 白色段最小宽度 |
| `CAR_TRACK_GAP_MERGE_PX` ★ | 3 | 白段间可跨过的暗缝(px)，对应胶带 |
| `CAR_TRACK_UNION_GAP_PX` | 12 | 并集合入间距 |
| `CAR_TRACK_MIN_ROWS` | 3 | 最少有效行 |
| `CAR_TRACK_LEARN_FRAMES` | 10 | 上电学习帧数 |
| `CAR_TRACK_REF_MIN_ROWS` | 8 | 参考最少覆盖行数 |
| `CAR_TRACK_WIDE_PCT` ★ | 140 | 环岛“变宽”百分比 |
| `CAR_CROSS_WIDE_PCT` ★ | 170 | 十字“变宽”百分比 |
| `CAR_TRACK_EXPAND_PX` ★ | 6 | 边线外扩判定像素 |
| `CAR_ELEM_ENABLE` | 1 | 0 = 只做普通循迹 |
| `CAR_ELEM_CONFIRM_FRAMES` ★ | 2 | 元素确认帧数 |
| `CAR_CROSS_MIN_ROWS/MIN_FRAMES/EXIT_FRAMES/MAX_FRAMES` | 3/3/2/200 | 十字状态机 |
| `CAR_RING_MIN_ROWS` ★ | 2 | 环岛入口行数阈值 |
| `CAR_RING_ENTER_FRAMES/BIAS_PX` ★ | 15/30 | 入环偏向 |
| `CAR_RING_INSIDE_MIN/MAX_FRAMES` ★ | 20/600 | 环内最短/最长帧数 |
| `CAR_RING_EXIT_CONFIRM_FRAMES/EXIT_FRAMES/BIAS_PX` ★ | 3/12/30 | 出环偏向 |
| `CAR_RING_COOLDOWN_FRAMES` | 80 | 元素结束后屏蔽帧数 |
| `CAR_TRACK_LOST_RESET_FRAMES` | 5 | 连续丢线复位 |

## 构建与烧录

1. 在 ADS 中 `File → Import → General → Existing Projects into Workspace`，选择本仓库目录；
2. `Build Project`（首次建议 `Project → Clean...` 后 Build All）；
3. 用 TASKING winIDEA 调试配置下载（本仓库的 `*.launch` 被 .gitignore 忽略，需要在 ADS 里
   `Debug As → Debug Configurations...` 新建：Device `TC264D`、Hardware `IFX_DAS`、Communication `USB`）；
4. ⚠️ **改过 `board_config.h` 后必须 `Project → Clean...` 再 Build**：这套工程的增量编译
   不会因头文件变化重编所有 `.c`（实测会出现 `cpu0_main.o` 仍用旧宏、循迹代码被链接器裁掉的现象）。

### 验证状态（重要）

- **编译**：ADS 1.10.10 + TASKING，**0 errors / 0 warnings**（全量构建）；
- **体积**：ROM 79,121 B / RAM 71,871 B（循迹模式配置下的完整程序）；
- **烧录**：已通过 ADS + winIDEA 下载到 TC264 并能运行；
- **实车标定**：**尚未完成**。环岛/十字/宽度阈值全部为经验初值，必须在赛道上逐项标定。
  详见下面的“实车调试顺序”。

## 实车调试顺序

1. **架空车轮**；上电先看摄像头页 `CAM:OK`、`FRAMES` 增长、`TRACK OK`、`ELEM:NONE`；
2. **前 10 个有效帧学习参考宽度**：把车摆在直道上上电（如果在环岛/十字处上电，参考会学错，断电摆正后重来）；
3. 确认舵机方向 `CAR_SERVO_SIGN`、中位 `CAR_SERVO_CENTER_US`、限幅 `CAR_SERVO_LIMIT_US`；
4. 确认电机方向 `CAR_MOTOR1/2_FORWARD`、编码器符号 `CAR_ENCODER1/2_SIGN`；
5. 低速跑普通直道/S 弯：误触发则增大 `CAR_TRACK_EXPAND_PX`/`CAR_TRACK_WIDE_PCT`/`CAR_CROSS_WIDE_PCT` 或 `CAR_ELEM_CONFIRM_FRAMES`，漏识别则减小；可先 `CAR_ELEM_ENABLE=0` 只跑普通循迹；
6. 环岛：`CAR_RING_ENTER_BIAS_PX`/`CAR_RING_ENTER_FRAMES`（入环力度与时长）、`CAR_RING_INSIDE_*`、`CAR_RING_EXIT_*`；对照屏幕 `ELEM:` 逐项调；
7. 十字：`CAR_CROSS_*` 与 `CAR_CROSS_WIDE_PCT`；
8. 强光/阴影导致白路断裂或误识别：优先调摄像头曝光/增益（逐飞库参数，本次未改），再调 `CAR_TRACK_MIN_CONTRAST`/`CAR_TRACK_GAP_MERGE_PX`。

## 仓库结构

```
.
├─ code/            应用层：摄像头、视觉、元素、控制、屏幕、IMU、按键、电机、舵机、编码器
├─ user/            CPU0/CPU1 入口、中断与 ISR 配置
├─ libraries/       逐飞 TC264 库 + Infineon iLLD（第三方，保留原有版权与许可）
├─ output/screen/   屏幕模拟预览图（v1 生成，可能与 v2 界面略有差异）
├─ Lcf_Tasking_Tricore_Tc.lsl  TASKING 链接脚本
└─ 引脚/IO 参考文档
```

## 已知限制

- 环岛/十字识别使用“宽度 + 边线相对参考外扩”的启发式，阈值需实车标定；复杂光照/阴影下可能误判。
- 未做坡道、车库、斑马线等其它元素。
- 环形赛道未做差速（两轮同目标）；IMU 不参与控制；无线/蜂鸣器/电池 ADC 未启用。
- `output/screen/` 的预览图由 v1 生成，仅作界面布局参考。

## 参考来源清单

| 来源 | 作者 | 借鉴部分 |
|---|---|---|
| [Fishashore/zero-off-set-car](https://github.com/Fishashore/zero-off-set-car) | Fishashore（队友） | 基础工程：引脚表、摄像头 VSYNC 门控/快照、10ms 控制框架、屏幕四页、舵机/电机/编码器封装 |
| [LiuSoso2007/TC264-ZongZuanFeng-Camera-Car](https://github.com/LiuSoso2007/TC264-ZongZuanFeng-Camera-Car) | LiuSoso2007 | 圆环多阶段状态机（确认/接近/入环/环中/出环/恢复）思路；单侧丢线/跳变判据；十字拐点与补线思路；OTSU 自适应阈值思路 |
| [逐飞 TC264 开源库（SEEKFREE）](https://gitee.com/seekfree/TC264_Library) | 成都逐飞科技 | MT9V03X/IPS200/GPIO/PWM/编码器等原生库 API 与例程命名风格 |
| [CN114863387A 一种循迹智能车赛道识别与分类方法](https://patentimages.storage.googleapis.com/50/1a/7f/8a54eb043b0e74/CN114863387A.pdf) | 专利公开文本 | 环岛“圆弧+缺口/三角形”特征与边线补线概念（仅思路） |
| [第18届智能汽车竞赛四轮车开源教学【3】边线提取](https://www.qidao123.com/bbs/thread-392375-1-1.html) | 社区开源教学帖 | 环岛状态划分与补线思路（仅思路） |

> 仅借鉴算法思路/状态机框架，未复制任何仓库的裸寄存器代码、第三方驱动或参数表。
> 所有阈值均为设计初值，未经实车标定。

## 许可证

仓库内 `libraries/` 包含逐飞 TC264 开源库（GPL-3.0）及 Infineon iLLD 等第三方代码，遵循各文件原有版权与许可声明。
本仓库应用层代码按 GPL-3.0 发布，完整文本见 [LICENSE](LICENSE)。
