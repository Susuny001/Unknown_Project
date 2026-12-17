# W · 烧饼搜寻

[选择分支](https://susuny001.github.io/Unknown_Project/) · [运行 W](https://susuny001.github.io/Unknown_Project/play.html?branch=W) · [运行 main](https://susuny001.github.io/Unknown_Project/play.html?branch=main)

第三问是全向信标，第四问中每枚信标独立地以 50% 概率变成定向，方向均匀随机。两问都从场地中心出发。策略只接收机器狗的公开操作接口和题号。数量、坐标、频道分配、发射距离和朝向在游戏中均保密。

## 计分

每局从出发计到机器狗主动结束，除以该局烧饼总数，单位为秒/枚。最后一口之后为确认覆盖而做的动作也计时。对 10–15 枚的计分局取算术平均，每局等权。16 枚局同样要全清，只从均值中剔除。任意一局漏吃，整组不给均值。

目标为第三问低于 200，第四问依次向 500、450、400、350、300 推进。网页的单局挑战标记沿用共用模拟器的 150 和 250 秒线。评估 W 时看十局面板的**非 16 枚退出均值**和全清数。

| 版本 | 种子 | 每问全清 | 每问计分局 | 第三问 | 第四问 |
| --- | --- | ---: | ---: | ---: | ---: |
| 接手基线 bb198691 | 10000–12999 | 3000/3000 | 2578 | 230.27 | 448.61 |

这组用于开发对比。验收时另取连续种子，在同一批地图上比较新旧版本。单个样本均值会波动。

## 本地复核

在仓库根目录使用 Python 3.12。两问求解入口为 [solution/flatbread_search.py](solution/flatbread_search.py) 中的 `solve(robot, question)`。计分器独立运行同一份 [模拟器](solution/flatbread_simulator.py)，可将逐局明细写到仓库外。

```bash
python -m unittest discover -s solution
python solution/w_score.py --seed 10000 --rounds 3000 --workers 3 --csv ../w-scores.csv
python solution/w_score.py --question 4 --seed 10000 --rounds 10
```

`--policy` 接受本地归档的求解器路径。CSV 中的 move、switch、listen、identify、eat 是各类动作的**整局秒数**。五项之和应与 stop 相同。per_item 是 stop 除以 total。

## 两个分支怎样对比

选择同一题号和种子，分别在两个入口开局。十局使用连续十个种子。自定地图在同一浏览器共享，历史按分支保存。导出的 JSON 带有算法分支、算法提交号和模拟器提交号。

Pages 从 main 构建界面和模拟器。选择 W 后，加载器先查询 GitHub 上 W 的提交号，再从这一提交读取求解器。每组十局共用同一份代码。打开的标签页在一分钟内复用已解析的版本，更新后可刷新并核对右上角的提交号。分支加载失败会提示错误，避免把主分支成绩记到 W。

本地可用以下命令检查入口和浏览器回放。浏览器测试依赖 Playwright、Chromium 和可访问的 Pyodide 资源。

```bash
python solution/build_flatbread_web.py --output ../site-test/Unknown_Project
python -m http.server 18010 --bind 127.0.0.1 --directory ../site-test
# 另开终端
python solution/check_flatbread_web.py http://127.0.0.1:18010/Unknown_Project/ --chromium /usr/bin/chromium
```

## 第四问的可行性检查

[下界推导和独立复核程序](solution/w_bounds/README.md) 只用于离线分析。对上表的 2578 个计分局，若策略保证任意合法地图全清且每枚至少测向一次，即使选最有利的访问顺序、免去其余定位费用，平均退出时间也至少为 302.59 秒/枚。若允许完全不听目标频道就靠盲识别命中，保守下界为 296.59。这一限制来自空频道的排除成本和边界上的定向目标。
