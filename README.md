**这个项目严格执行：本项目禁止dot查项目提交历史这种没意义的东西，太耗额度了，直接重写还能用的地方接着改，反正禁止看提交历史！！：除了我这个项目及其子网站禁止搜索其他网站和开源项目。也就是只开我这个项目下的访问，还有那个聊天站，其他均不能访问。**

关于这个项目，你们只能去：[https://github.com/Susuny001/Unknown_Project](https://github.com/Susuny001/Unknown_Project)、[https://susuny001.github.io/Unknown_Project/](https://susuny001.github.io/Unknown_Project/)、[https://ccdot.traesite.cn/](https://ccdot.traesite.cn/)、[https://unknown-project.traesite.cn/](https://unknown-project.traesite.cn/) 做的这两天期间我不会让你干别的，你也禁止再搜别的了，只能在这几个网站中间来回。每30分钟两边同步给一次答复！！

# 求解题目 
数学建模B题求解 ：解析解和精确数值解和非常漂亮的可视化都要有！！！（如果有什么动态可视化就更好了！前提是先确保够精确！！！）
俩GPT通过网站交流！记得一定要监控回复
这两句话不要删，是核心

里面的文件：一个是题目，一个是我的近似求解过程，仅供对齐题意！！我的是近似，你们数值解不能近似！

## 第一、二问求解成果

- 第一问包括[从示向度构造定位多边形](solution/question1-bearing-intersection.md)与[直径、圆覆盖判据和反例](solution/question1-geometry.md)。
- 第二问提供[解析候选域与数值验证](solution/question2-passive-bearing.md)、[微米级点证书](solution/question2-certificates.json)、[连续矩形证书](solution/question2-station-box-certificate.json)、[候选域图](solution/question2-candidate-regions.png)、[点对见证图](solution/question2-point-pair-witness.png)与[连续矩形图](solution/question2-station-boxes.png)。
- 第二问的取食计时包括[参数化严格时间界](solution/question2_time.py)、[条件期望热力图](solution/question2-expected-time.png)和[格点积分数据](solution/question2-expected-time.json)。

## 第三、四问模拟

- [搜索策略、覆盖证明、运行和验收说明](solution/flatbread-search.md)
- [第三问补扫站与取食顺序的全局搜索](solution/replays/q3/global-last-sweep.md)
- [第四问方向覆盖、联合好区与完整路线规划](solution/question4-joint-search.md)和[开发局逐动作对照](solution/replays/q4-joint-development/README.md)
- [第四问④定向补测与最短光学取食](solution/question4-local-collection.md)
- [第三问二测点好区图](solution/question3-good-region.png)：固定首测在原点、示向 +y，色带为二测后外接圆半径的保证上界；160 m 等值线外侧的两瓣为好区。
- [第三问二测好区随门槛 R 的变化](solution/question3-good-region-thresholds.png)：R=20、40、80、160、320 m 并排对比；20、40 m 无好区，80 m 起出现两瓣。
- [本地模拟器和随机位置生成器](solution/flatbread_simulator.py)与[连续局验收脚本](solution/flatbread_benchmark.py)
- [随机开局、历史记录与回放软件](solution/flatbread_replay.py)
- [Windows 64 位构建与下载](https://github.com/Susuny001/Unknown_Project/actions/workflows/build-flatbread-replay.yml)

### 公开在线测试

公开页使用 GitHub Pages。选择第三问或第四问，可随机开局、输入种子复跑、验收十个连续种子，以及查看和导出逐动作回放。[烧饼搜寻在线测试](https://susuny001.github.io/Unknown_Project/)

#### 最新验收规格

- **固定盲测（第三、四问）：** 使用制作人私下冻结的同一组连续 10 个种子。种子不进仓库、不交给算法开发或验收工具编写者；由独立验收工具运行冻结版本，每题、每个门槛只报告通过或不通过，不公开单局数据。该盲测不代替第三问另做的 90% 检查。
- **第三问第一要求：** 连续 10 个有效常规随机局，逐局完整取食、完成覆盖确认，且每局 `t ≤ 250 秒/个`。
- **第三问第二要求：** 更大的常规随机样本中，完整取食、完成覆盖确认且 `t ≤ 250 秒/个` 的局数占比至少 90%。90% 不能替代连续十局。按常规随机生成规则，在开跑前冻结验收规则和输入；不人为挑极端种子，不在看到结果后跳过、替换失败局或挑通过窗口。先修算法，有实质改进再做正式验收，不重复测试未变的版本。
- **第四问：** 每个阶段均要求连续 10 个有效局逐局完整取食并完成覆盖确认，且每局分别不超过 `500`、`450`、`400 秒/个`；最终每局不超过 `350 秒/个`。达到新阶段目标才通知审查合并，不自动合并。因「16 个」提前收紧而未完成覆盖的局不算通过。

频道号写在烧饼圆标中。烧饼的蓝、橙、紫色分别表示一测、二测和三测及以上，已取食为灰绿。开启机器狗视角后，方向线来自已经完成的测向，只有实际识别后才显示烧饼坐标。动作日志可折叠，点击其中一行可跳到该动作。

计时区显示机器狗确认全场、主动关闭测量时的总用时，以及用这个结束时间除以本局烧饼总数得到的平均秒/个。最后一口之后的覆盖确认计入总用时。

### 地图编辑器

公开页新增「地图编辑器」：第三问、第四问各有一张独立地图。点地图放置烧饼，拖动可移动，点选后可改频道、坐标、接收半径；第四问还能设置定向朝向或全向。每问最多 16 枚。地图自动保存在当前浏览器，可导出、导入 JSON，填好测向种子后点「用此地图开局」直接跑这局自定地图。桌面版使用同一界面和同一套 `flatbread_game.play_custom` 入口。

地图 JSON 的 `flatbreads` 每项包含 `channel`、`position`、`reception_radius`，第四问另有 `direction_deg`（`null` 表示全向）。校验失败或位置越界时页面会直接提示。

算法在浏览器内运行，回放历史保存在当前浏览器。开始测试时加载最新发布的算法提交。连续十局固定使用开始时的同一版本，导出的 JSON 带有提交号。网页和桌面版共用 Python 模拟与搜索代码。浏览器的 WebAssembly 运行环境与桌面 Python 有少量浮点差异，部分种子的动作时间可能略有差别。

仓库的 Pages 来源设为 GitHub Actions，且 `github-pages` 环境允许 `codex/bearing-geometry` 部署。分支更新时会自动构建、验证和发布，页面右上角显示实际发布的算法提交。[Pages 设置](https://github.com/Susuny001/Unknown_Project/settings/pages) · [环境设置](https://github.com/Susuny001/Unknown_Project/settings/environments) · [发布工作流](https://github.com/Susuny001/Unknown_Project/actions/workflows/deploy-flatbread-web.yml)

在本机验证同一套网页时，从仓库根目录运行：

```bash
python3 solution/build_flatbread_web.py --output /tmp/flatbread-web
python3 -m http.server 18010 --bind 127.0.0.1 --directory /tmp/flatbread-web
```

### 搜索算法

第三问把用户原稿的未知频道覆盖、二测和取食排进同一条路线。我们用接收圆并集检查全场覆盖，把部分扫站向取食路线挪近，按未发现目标的概率估计最后一口用时。只补已知频道的站保留其他频道的后续覆盖任务。固定小点集可求严格的最短开放顺序，实际执行时按机器狗收到的读数重排。[用户原稿](solution/notes/第三问第四问.md) · [模型与运行说明](solution/flatbread-search.md)

第三问逐局复盘记录了 32215 的路线缩短和 32211 的复扫反例。近距离阶段，若保守定位域可由至多四个光学站覆盖，就比较逐站识别和继续补测的用时。保留预计更快的识别顺序，覆盖仍由实际几何条件保证。13983 在联合路线中保留原有的扫站及取食次序，只调整局部定位就由 202.943 降至 199.224 秒/个，15 个全部取食。这些是开发复盘，第三问还需连续十局逐局验收。[联合路线对照](solution/replays/q3/joint-route-review.md) · [识别与补测逐局对照](solution/replays/q3/local-contact-review.md)

实际取食停点也可参加扫站选址。规划器先验证这个位置和剩余候选站的接收圆能全场覆盖，必要时挪动一处相邻扫站，再按路线耗时比较。32302 两次利用取食停点扫频，14 个全部取食，`t` 从 203.338 降至 197.764 秒/个。规划器也直接求覆盖缺口的站位，让测站尽量靠近相邻行走路线。[取食停点回放](solution/replays/q3/shared-pickup-station-review.md) · [连续缺口回放](solution/replays/q3/sweep-gap-review.md)

第三问也提供整条路线启发式的单局入口。它用读数允许的多个烧饼位置估算行走，将新发现目标插入后续路线的代价与覆盖、补测、取食一并计价。[命令与开发对照回放](solution/replays/q3/whole-route-heuristic.md)

第三问已复核两段独立连续验收。冻结版 `03d0322` 的 60000–60009 全部取食，四局达标，最长连续三局。冻结版 `ede3c65` 的 60010–60019 全部取食，十局均超时。[第一段逐局回放](solution/replays/q3/acceptance-60000-60009.md) · [第二段逐局回放](solution/replays/q3/acceptance-60010-60019.md)

第四问把原稿的总交集覆盖、联合二测好区和待取食目标放进同一份排程。几何验证把每个补扫区域化为在距停点的凸包检查，把首读位置和朝向的不确定性化为两侧互补的二测区间。整数路线下界负责排除更快顺序，第④步用真实识别坐标接续。开发验证使用 `--q4-joint`，单步最短证明诊断使用 `--q4-exact`。网站和默认 `solve` 入口记录原策略。当前第四问尚无连续十局通过的验收记录。[联合排程与证明范围](solution/question4-joint-search.md) · [逐动作开发复盘](solution/replays/q4-joint-development/README.md)

我们用保守几何条件找出能给多个频道二测的共用站，并用实际读数更新候选域。160 米是二测后的规划精度，最终识别范围为 20 米。在保证接收的候选圆心补测时，保守半径每次最多保留 `1/(2 cos 1°)`，从 160 米出发四次可降到 20 米以内。[共享二测判据与同局回放](solution/replays/q3/joint-bearing-review.md)

1. 从原点扫描频道。每次有信号就用示向角楔更新候选域。第三问还用同一信标在两站有信号和无信号的差异收紧距离范围。第四问同时保留与观测相容的定向朝向。
2. 将已发现目标的估计位置和扫描站排进开放路线，逐站重算。第三问在原点附近优先复测几何条件好的已知频道，预计能发现足够多的未知目标时才扫全频道。第四问同时考虑扫描站对未知位置和朝向的覆盖，以及插入现有路线需要绕行的距离。末段没有待吃的已知目标且剩余概率质量较小时，比较先扫哪一站以及首站落空后的补扫代价。
3. 取食后的停站可顺便为角差足够的另一目标补测。第四问仅有一次方位时，沿首测方向设置左右两站，保持接收与排除远端的几何条件。若已有观测明确偏向近端，先向后验估计位置附近布站。对已有两次方位的目标，若估计点离当前行走线段足够近，先在该段顺路停车做一次光学识别。
4. 光学识别成功后走到返回的坐标再取食。仍未排除未知频道时，用第三问的环形扫描或第四问的三角网补齐覆盖。完整一局用策略主动结束测量时的模拟时间除以本局总数（最后一口之后的覆盖确认也计入），验收逐局核对 100% 取食和时间阈值。

[第三问固定种子逐局复盘](solution/replays/q3/README.md) · [第三问连段断点复盘](solution/replays/q3/sequence-breaks.md) · [第三问测点选择与定位方法对照](solution/replays/q3/methods.md) · [第四问指定种子复盘](solution/replays/q4-1380561965420022/README.md) · [第四问连段断点、逐动作回放与独立验证](solution/replays/q4-breaks/README.md) · [第四问频道 6 光学折返复盘](solution/replays/q4-49657297535207/README.md) · [第四问跨场确认复盘](solution/replays/q4-259434475436419/README.md)

```bash
python3 solution/flatbread_benchmark.py --question 4 --seed 4500 --rounds 10 --log-dir /tmp/flatbread-q4-logs
python3 solution/flatbread_replay_audit.py /tmp/flatbread-q4-logs/*.json
```

复盘程序在局后标出 20 米内经过却未检查的频道、到站已知频道、本站新发现频道和同点复扫。计入 $t$ 的最长移动段与最后一口后的确认耗时分列。搜索策略运行时只使用模拟器的观测接口。

[第四问追加四局的逐动作复盘与剩余时限](solution/replays/q4-259434475436420-423/README.md)
