# 第四问百万局压力测试

基线冻结为 `d4e574ec71d8576b6b5844cff5a5b99342f24ef7`。100,000 个母种子各对应 10 个不同的轮次种子，共 1,000,000 局。编号每五个母种子固定分出一个作为独立验证，开发和验证分别有 800,000、200,000 局。映射在开始模拟前生成并计算哈希，母种子与轮次种子处在两段独立整数区间。轮次种子的映射在使用的区间内一一对应。[冻结配置](campaign.json)

每一局独立生成场景。策略入口只接收模拟器的机器狗动作接口。逐局通过要求全部吃完、最后一口时刻除以该局总数不超过 300 秒。压力测试的连段只在映射顺序及已经完整落盘的局内统计，碰到未运行的记录或开发与验证的边界就断开。原来的连续十局验收仍单独检查。

## 运行和恢复

下面的命令从冻结提交运行。选择四个进程适合当前四核配额，输出按分组和批号保存。每批目录在全部写入后才提交为完成，恢复时复用已落盘批次。模拟异常单列，不能计入正常完成局数。开发组先执行，独立组只供策略冻结后的验证使用。

```bash
root=/workspace/scratch/q4-million
python3 solution/flatbread_pressure_manifest.py --root "$root"
git worktree add --detach "$root/baseline" d4e574ec71d8576b6b5844cff5a5b99342f24ef7
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 solution/flatbread_pressure.py --root "$root" --workers 4 --group all
python3 solution/flatbread_pressure_report.py --root "$root" --group development
```

每局以 `games.jsonl.gz` 保存映射索引、取食数、逐局用时、阈值判断和轻量动作记录。轻量动作记录包含动作类型、频道、测向读数、移动坐标和用时，坐标和移动时间分别以 0.1 米和 0.1 秒量化。按冻结版本和轮次种子能重放完整精度的动作。运行异常、漏吃，以及满足严重异常条件的局也直接保存完整回放。每批的 `summary.json` 包含算法版本和真实完成量。

当前四类标记分别是局部折返、同一频道连续光学识别失败、连续补扫没有新发现，以及定位后长时间未取食。一个局可以有多个标记。补扫和等待区间可能包含其他有用动作，也可能彼此重叠。区间长度用于挑选代表回放，只有在同一局改变目标分支后实际减少的最后一口前用时才作为可归因额外耗时。

重放指定轮次时，先进入冻结版本的工作树。即使这局超时，命令也会写出回放。

```bash
cd /workspace/scratch/q4-million/baseline
PYTHONDONTWRITEBYTECODE=1 python3 solution/flatbread_benchmark.py --question 4 \
  --seed 4974009058896384116 --rounds 1 --log-dir /tmp/q4-pressure-replay
```
