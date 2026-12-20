# 机器狗烧饼搜寻

[题面](B题/B题-烧饼搜寻版.pdf) · [在线评测和回放](https://susuny001.github.io/Unknown_Project/) · [算法说明](solution/flatbread-search.md) · [最新成绩和接手断点](HANDOFF.md)

在 `main` 上独立求解第三、四问。只维护一份 [HANDOFF.md](HANDOFF.md)，覆盖更新复测结果、有效改动、已排除的方向和下一步。保留前两问、覆盖证明、复现实验和运行测试站所需文件。

## 持续有效的限制

- 本轮接手时刻为 2026-12-19 15:20:43 UTC。固定历史界线为 **2026-12-18 15:20:43 UTC**，续接、换人或压缩会话均不改变。优先只读当前 main。禁止查看界线前的提交、差异、历史快照，也禁止经 blame、PR、缓存或其他分支绕行。旧 SHA 仅作标识。
- 题目改编自 CUMCM，必须独立求解。可查通用算法、工具和 API 文档。禁止查找数学建模参考、原赛题、题解、论文或他人实现，禁止用题干或特有词反查。除自己的项目外，疑似数模仓库尤其标有 A 题、B 题、C 题的均跳过，发现后立即退出。

## 验收

每题正式种子固定为 1–15000。每局都须全清并合法主动退出，任一局失败则该题整批无效。只能使用 Robot 的公开观测，不能按种子特判、读取隐藏数据、改动模拟器和评分规则或凭概率提前结束。

每个少于 16 饼的对局分别用 `time_until_strategy_stops_s / total` 计分，包含最后一口后的行走和确认。对这些局等权取算术平均。16 饼局仍须全清，单列局数并排除在速度均值之外。

第三问目标 ≤200 秒/饼。第四问首次正式达到 ≤500、≤450、≤400、≤350、≤300 秒/饼时分别通知，已复验档位不重复通知。开发对照只用大于 15000 的种子，不用于宣布达标。

## 从仓库根目录运行

使用 Python 3.10 或更高版本。先在当前工作树保存一次开发对照，修改策略后再跑同批种子。下例的临时目录仅用于一次对照。

```sh
sample=$(mktemp -d)
python -B solution/flatbread_compare.py --first 86000000 --rounds 512 --jobs 4 --save "$sample/before.json"
# 修改策略后
python -B solution/flatbread_compare.py --first 86000000 --rounds 512 --jobs 4 --against "$sample/before.json"
python -B -m unittest discover -s solution
python -B solution/verify_flatbread_edges.py
python -B solution/flatbread_official.py --jobs 4
```

通过验收且有改进后直接提交、推送 main。GitHub Actions 构建 Pages，保留 main 和 W 的独立入口。网站首页可选分支运行一键评测，显示算法和模拟器版本及两题各自的秒/饼，某题失败时不显示该题成绩。

部署后用安装了 Playwright 和 Chromium 的环境实际运行公开站。脚本核对 main 的完整 SHA、加载的源码、两题的全清与动作总时间。按安装位置调整浏览器路径。

```sh
python -B solution/check_flatbread_web.py https://susuny001.github.io/Unknown_Project/ --chromium /usr/bin/chromium --verify-main "$(git rev-parse HEAD)"
```
