# 第三、四问：验收核验和趋势图

这里仅有工具和合成自测，不含正式输入、原始回放、密钥或实测图。不会部署网站或启动游戏。

- [回执核验](README.zh.md)：版本、时间、完整收集和独立覆盖分开核对。网站回执自身不带可信采集证明；没有同期证据不能宣称正式通过。
- 趋势图：`python3 plot_acceptance.py --trend --window-start <首个半小时检查时段的ISO时间，含时区> private-snapshots.csv private-trend.svg`。私有 CSV 表头是 `question,checked_at,seconds_per_item`，每行为对应题号固定十局中最大的秒/个。横轴是真实验收时间，两题在同一坐标系；24 槽中缺测留空，不补零、不重复上次结果。
- 自测：`python3 -B -m unittest -v test_receipts test_plot_acceptance`。
