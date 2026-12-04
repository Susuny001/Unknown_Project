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
- [本地模拟器和随机位置生成器](solution/flatbread_simulator.py)与[连续局验收脚本](solution/flatbread_benchmark.py)
- [随机开局、历史记录与回放软件](solution/flatbread_replay.py)
- [Windows 64 位构建与下载](https://github.com/Susuny001/Unknown_Project/actions/workflows/build-flatbread-replay.yml)

### 公开在线测试

公开页使用 GitHub Pages。选择第三问或第四问，可随机开局、输入种子复跑、验收十个连续种子，以及查看和导出逐动作回放。正式验收逐局要求全吃完。第三问每局 `t ≤ 200 秒/个`，第四问每局 `t ≤ 300 秒/个`。连续十局都满足才通过。[烧饼搜寻在线测试](https://susuny001.github.io/Unknown_Project/)

算法在浏览器内运行，回放历史保存在当前浏览器。开始测试时加载最新发布的算法提交。连续十局固定使用开始时的同一版本，导出的 JSON 带有提交号。网页和桌面版共用 Python 模拟与搜索代码。浏览器的 WebAssembly 运行环境与桌面 Python 有少量浮点差异，部分种子的动作时间可能略有差别。

仓库的 Pages 来源设为 GitHub Actions，且 `github-pages` 环境允许 `codex/bearing-geometry` 部署。分支更新时会自动构建、验证和发布，页面右上角显示实际发布的算法提交。[Pages 设置](https://github.com/Susuny001/Unknown_Project/settings/pages) · [环境设置](https://github.com/Susuny001/Unknown_Project/settings/environments) · [发布工作流](https://github.com/Susuny001/Unknown_Project/actions/workflows/deploy-flatbread-web.yml)

在本机验证同一套网页时，从仓库根目录运行：

```bash
python3 solution/build_flatbread_web.py --output /tmp/flatbread-web
python3 -m http.server 18010 --bind 127.0.0.1 --directory /tmp/flatbread-web
```

### 搜索算法

第三问的联合路线延续了原稿的扫站、二测、取食共排行程。实现同时比较这几类首步并按读数重排。加入整场接收圆并集检查、把预计测站向取食路线挪近，以及按剩余未发现概率估计最后一口用时。同一站若只补已知频道，其他频道的覆盖任务继续保留。固定小点集可求严格的最短开放顺序，真实场景位置和未来读数由机器狗逐步观测。[模型与运行说明](solution/flatbread-search.md)

第三问逐局复盘记录了 32215 的路线缩短及 32211 的复扫反例。回放可查每一站之前已有的读数、实际新增的频道，以及哪些覆盖在最后一口之后补齐。[联合路线对照](solution/replays/q3/joint-route-review.md)

第三问沿用附件把未知频道覆盖、二测与取食放在同一张路线图上的思路。我的补充是用保守几何条件找出足以给多个频道二测的共用站，并用实际读数更新候选域。160 米是二测后的规划精度，最终仍按 20 米的识别范围取食。圆心继续补测的缩小比率是 `1/(2 cos 1°)`。从 160 米出发，四次可以把保守半径降到 20 米以内。实测中若更早可以光学识别，继续补测会增加耗时。[用户原稿](solution/notes/第三问第四问.md) · [共享二测判据与同局回放](solution/replays/q3/joint-bearing-review.md)

1. 从原点扫描频道。每次有信号就用示向角楔更新候选域。第三问还用同一信标在两站有信号和无信号的差异收紧距离范围。第四问同时保留与观测相容的定向朝向。
2. 将已发现目标的估计位置和扫描站排进开放路线，逐站重算。第三问在原点附近优先复测几何条件好的已知频道，预计能发现足够多的未知目标时才扫全频道。第四问同时考虑扫描站对未知位置和朝向的覆盖，以及插入现有路线需要绕行的距离。末段没有待吃的已知目标且剩余概率质量较小时，比较先扫哪一站以及首站落空后的补扫代价。
3. 取食后的停站可顺便为角差足够的另一目标补测。第四问仅有一次方位时，沿首测方向设置左右两站，保持接收与排除远端的几何条件。若已有观测明确偏向近端，先向后验估计位置附近布站。对已有两次方位的目标，若估计点离当前行走线段足够近，先在该段顺路停车做一次光学识别。
4. 光学识别成功后走到返回的坐标再取食。仍未排除未知频道时，用第三问的环形扫描或第四问的三角网补齐覆盖。完整一局用最后一口的模拟时间除以本局总数，验收逐局核对 100% 取食和时间阈值。

[第三问固定种子逐局复盘](solution/replays/q3/README.md) · [第三问连段断点复盘](solution/replays/q3/sequence-breaks.md) · [第三问测点选择与定位方法对照](solution/replays/q3/methods.md) · [第四问指定种子复盘](solution/replays/q4-1380561965420022/README.md) · [第四问连段断点、逐动作回放与独立验证](solution/replays/q4-breaks/README.md) · [第四问频道 6 光学折返复盘](solution/replays/q4-49657297535207/README.md) · [第四问跨场确认复盘](solution/replays/q4-259434475436419/README.md)

```bash
python3 solution/flatbread_benchmark.py --question 4 --seed 4500 --rounds 10 --log-dir /tmp/flatbread-q4-logs
python3 solution/flatbread_replay_audit.py /tmp/flatbread-q4-logs/*.json
```

复盘程序在局后标出 20 米内经过却未检查的频道、到站已知频道、本站新发现频道和同点复扫。计入 $t$ 的最长移动段与最后一口后的确认耗时分列。搜索策略运行时只使用模拟器的观测接口。

[第四问追加四局的逐动作复盘与剩余时限](solution/replays/q4-259434475436420-423/README.md)
