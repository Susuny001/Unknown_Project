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
