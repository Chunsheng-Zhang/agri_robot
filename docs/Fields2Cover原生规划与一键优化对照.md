# Fields2Cover 原生规划与一键优化对照

`test_coverage_all_fields.py` 默认进行离线配对对照。每个 WKT 地块只做一次 UTM 投影，保留原始孔洞，两套算法读取同一份米制边界。脚本与实车控制系统独立。旧的 OpenNav ROS 演示批测通过 `--legacy-demo` 调用。 [命令入口](../open_navigation_ws/src/navigation_ws/test/test_coverage_all_fields.py) · [对照实现](../scripts/compare_coverage_planners.py)

每块地在原始外边界上自动选一个共同起点，优先尝试最长边中点。两套算法先沿同一条直线驶到最大安全连通区域，再各自接入首条作业行。共同直线接入段在离线对照中校验中心线与禁入区净空，初始航向沿接入方向，从安全区端点开始校验完整车体净空。边界外空间未知，接入段仅用于离线对照。接入时关闭机具，长度、空驶和转向计入比较。原生端比较自由开放路线及其反向访问，也可用安全区端点作原生 TSP 引导。

## 两套规划分别怎么选

| 项目 | Fields2Cover 原生候选 | 项目当前一键优化 |
|---|---|---|
| 主体和收边 | 原生 `ConstHL` 生成收边候选，默认比较 0 至 4 圈 | 主体作业与按连续漏作宽度和长度生成的局部补边 |
| 分区 | 整田不分解，或 BCD、梯形分解各试 0° 和 90° | 默认整田排线；`--generate-decomp` 启用 0° BCD，与 Web 分区选项对应 |
| 作业方向 | `BruteForce` 按 1° 步长分别优化 `NSwath`、`NSwathModified`、`SwathLength`，分区后各区独立选方向 | 每区用 `NSwath` 比较 1° 网格、PCA 主方向和两条最长边方向，同分时近矩形优先最长边、第二长边、PCA、网格；其他区域优先 PCA、最长边、第二长边、网格 |
| 顺序 | 原生 OR-Tools 对全部作业行排序，比较 Automatic 和 Guided Local Search。完整保留原生主体连接 | 主体和补边作业段统一排序，采用原生 OR-Tools Automatic，完整保留段间连接 |
| 跟踪运动模型 | 借用项目统一动作转换，将原生直线路线和收边表达为前进直行及原地转向。公共安全路由衔接收边，保持原生主体连接 | 原有前进直行及原地转向路径和净空验证 |
| 结果选择 | 在通过路径和净空验证的原生组合中选综合代价最低的路径 | 输出通过路径和净空验证的路线及其综合代价 |

比较面向同一台履带车。角度、分解与求解预算有限，结果代表本轮搜到的最佳可行候选。双方使用同一机具矩形矢量扫掠重算覆盖率、重复率、总长和点转，机具关闭的路段只计入行驶量。12 月 2 日归档体现当日的粗筛和收边规则。 [Fields2Cover 排线](../agri_robot_ws/src/agri_path_planning/agri_path_planning/native_layouts.py) · [共同评价](../scripts/compare_coverage_planners.py)

## 参数与输出

默认幅宽 6 m、车宽 0.20 m、车长 0.45 m、安全余量 0.05 m、采样间距 0.10 m。两套规划每块地默认各有 180 秒搜索时间，与 Web 一键优化共用默认值。双方都要求通过相同的路径和净空检查，覆盖率参与四目标评分并取消 95% 筛选门槛。原生 OR-Tools 单次搜索默认 1 秒。基准侧的候选数预算限制 TSP 调用次数，当前一键规划对最终路线进行一次完整评价。Python 两侧各用独立子进程，保留时间、内存保护和失败日志。

默认入口自动加载已构建的项目环境，规划子进程沿用同一套 Python 包和 Fields2Cover 动态库路径。临时目录和 Matplotlib 缓存默认在 `.runtime/coverage_planners/`。旧 ROS 演示入口 `--legacy-demo` 仍需手动加载项目环境。

```bash
cd /home/zhang/agri_robot/open_navigation_ws/src/navigation_ws/test
python3 test_coverage_all_fields.py \
  --width 6 --fields ee_field_136,ee_field_138,lt_field_102,lt_field_76,nl_field_110,nl_field_729253,nl_field_586195
```

可用 `--sample-per-country` 分层抽样，或用 `--fields` 固定输入。省略地块筛选时使用整个数据集。`--timeout` 可指定每套算法每块地的时间，`--tsp-time-limit` 控制原生单次 TSP 求解，`--native-max-rings` 控制原生最多试几圈。输出默认保存在 `.diagnostics/coverage_planners_<时间>`。`per_field.csv` 记录逐地块结果和失败原因，`summary.json` 记录规划成功数和配对胜出数，`manifest.json` 保留参数、文件清单和程序指纹，`cases/` 保留候选和路径动作。覆盖率、耗时等配对均值按双方均规划成功的同一批地块计算。

“当前项目算法”与 Web 一键优化调用同一份 `optimize_hybrid → optimize_swaths`。分区默认关闭，复现网页勾选分区时追加 `--generate-decomp`。`manifest.json` 和 `cases/<地块>/job.json` 保存 `parameters.generate_decomp`，当前方案报告另记实际应用状态和分区数量。幅宽、车辆参数和预算按本次命令传入，默认幅宽继续采用用户指定的 6 m。与网页比较某次具体结果时，应对齐这些参数、地块和入口。该离线对照沿用两算法共用的边界接入点。

默认每完成一块地便生成 `plots/<地块名>.png`。左侧为项目一键优化，右侧为 Fields2Cover，两侧采用相同坐标比例。绿色圆点位于原始地块外边界，表示共同起点，红色方块为各自终点。各侧标题显示实际规划耗时 `Planning time`，规划成功时还显示覆盖率、重复覆盖率、路径总长、原地转向次数和综合代价。`cases/<地块>/job.json` 的 `common_start_xy` 和 `common_safe_entry_xy` 分别记录边界起点与安全区接入点，两侧报告的 `path_start_xy` 保存实际起点，`per_field.csv` 记录米制起点坐标。输入几何无效时，原因见 `per_field.csv`。可传 `--no-plots` 跳过绘图。

## 6 m 首轮样本

沿用此前固定 50 块清单，从爱沙尼亚、立陶宛和荷兰分别取有孔洞、无孔洞类别下面积最小的一块，再加入最近在网页规划过的 `nl_field_586195`。共 7 块，3 块带孔洞。该选取覆盖有无孔洞两类场景，面向小地块及近期案例。 [此前固定样本](../.diagnostics/fields50_20261114/manifest.json) · [本轮输入与参数](../.diagnostics/fields2cover_vs_current_6m_20261202/manifest.json)

本机 Fields2Cover 构建版本为 2.0.0，使用工作区中的 Python 绑定和动态库。当前一键方案达标 7/7，原生候选达标 6/7。`lt_field_102` 的原生路线最高已验证覆盖率为 93.88%。双方均达标的 6 块中，当前方案综合代价胜出 4 块，Fields2Cover 胜出 2 块。 [逐地块指标](../.diagnostics/fields2cover_vs_current_6m_20261202/per_field.csv) · [配对汇总](../.diagnostics/fields2cover_vs_current_6m_20261202/summary.json)

| 配对平均指标 | 当前一键优化 | Fields2Cover 原生候选 |
|---|---:|---:|
| 覆盖率 | 97.70% | 97.36% |
| 重复覆盖率 | 0.44% | 约 0% |
| 总长度 | 3728.29 m | 3678.06 m |
| 非作业长度 | 257.61 m | 262.07 m |
| 点转次数 | 49.33 | 54.67 |
| 四目标综合代价 | 0.14386 | 0.14577 |
| 单次规划耗时 | 6.70 s | 75.74 s |

原生端在 3 块地到达时间预算，保留了此前已完成净空与覆盖验证的最佳候选。单次原生调用返回后才检查总时间，所以这些地块实际记录略超过 90 秒。耗时包含各自的搜索和正式候选评价。当前一键路径的独立复算单列在搜索计时之外。`.diagnostics/fields2cover_vs_current_6m_20261202/cases/` 保存了候选、动作和按地块区分的坐标文件。 [路径图册](../.diagnostics/fields2cover_vs_current_6m_20261202/path_comparison.pdf)
