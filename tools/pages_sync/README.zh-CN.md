# 把已验收算法同步到现有验收网页（未启用模板）

固定原网址：https://susuny001.github.io/Unknown_Project/ 。这不是新建站点；目录里的 `.yml.example` 放在候选分支不会触发部署。只有维护者将模板安装在指定位置并停用旧发布器后才生效。不要把私下盲测种子、记录或私有密钥放进本目录。

## 维护者一次性安装

1. 先保存当前生产根目录的完整工件。本目录附原 `production-baseline.zip`，来自旧部署 48757253568、工件 16506452832：
   `5cb0cf1abea5bfaf316221dca2dce436b67705e87bc19457d973736d6ebd3865`。如文件缺失，用已登录 GitHub CLI 的账户运行 `python3 tools/pages_sync/promote.py save-baseline tools/pages_sync/production-baseline.zip`。只接受这份原 ZIP 的固定摘要，不用现有目录的猜测副本。
2. 把本目录的脚本、测试、原 ZIP 和说明放进**可信默认分支 main**的同一路径。把模板原样安装为 `.github/workflows/promote-existing-pages.yml`。发布文件的名称不能更改；工作流只信任 main 上的脚本。保留原 Pages 设置、域名、环境保护，勿创建第二个网站。
3. 在仓库 Actions 停用原 `deploy-flatbread-web.yml`（Publish public flatbread replay）；等它所有在途发布结束。确认没有其他程序在写相同的 Pages 站。新脚本会检查旧工作流为 `disabled_manually`；不能取得独占发布权就不部署。
4. 最初可以在新工作流按“Run workflow”，选择 main，输入当前候选头对应的已成功 **push** run ID。示例 `48801552513` 只对应 `fadfe98a403d15a374db35745131e71140a30aaf`；分支若已前移，请用新头对应的成功 run。以后 `dot/pages-q3-q4-candidate` 的 Candidate Pages consistency 成功完成会自动触发，无须每次手动。
5. 看最后一项“Confirm the existing public URL actually serves this SHA”。它用唯一查询参数、禁用缓存、禁止跳转，逐字节核对线上 index、release 指针、带 SHA 的 release、实际 Worker。任务成功后才告知使用者上线；部署成功但外部核查超时，应说明未核实，不要捏造已生效或直接重发。

## 怎样保住原站及旧地址

- 首次从已部署的 4b8618af 全站 tar 开始，在线 HTML 和 release 必须与 tar 原件相同。实查该 tar 有 `index.html`、`release.json`、`.nojekyll` 和四个旧地址 `app.js`、`online.js`、`online-worker.js`、`styles.css`。四个旧文件保持原字节；新首页转向带完整 SHA 的新资产。若实站内容与工件不一致，停下人工核对，不猜测。
- 以后保存一个小的 `flatbread-pages-sync.json`，标明当前已上线的可信发布 run ID。每次只读取**现役** run 的完整已部署工件当底稿（不查历史、不零起点重建），核对部署工作流身份、存档摘要和线上原件。除首页、release 指针、控制文件之外，旧 SHA 的 JS、CSS、release、旧 URL 及其他未管理资产保持原样，避免旧浏览器 404。
- 整个作业持有同一个 `flatbread-pages` 并发锁；在环境审批后、实际部署前再核对候选头及准备时的生产版本。旧包、过期审批、证据不一致、同名版本文件的数据冲突一律拒绝。GitHub 如取消等待中作业，可对当前版本的同一成功 push run 重新手动执行。
- 工件受仓库保留期与体积上限约束。若长期无发布而现役工件已过期、上次 Jobs 未成功收尾、归档超出上限，**自动发布停止**，不退回 4b8618af 重建，也不删除旧版本。维护者应先保留当前已部署工件的完整备份；恢复/调整发布底稿或清理旧资产须单独审查。

## 本地验收（不部署）

```sh
cd tools/pages_sync
python3 -m unittest -v test_promote
```

若手上有当前同次 CI 的 `candidate.zip` 和 `evidence.zip`，还可在该目录验证真实 SHA（下面仅为此版示例）：
```sh
python3 -c "from pathlib import Path; import promote as p; print(sorted(p.verified_site('fadfe98a403d15a374db35745131e71140a30aaf',Path('candidate.zip').read_bytes(),Path('evidence.zip').read_bytes())))"
```

脚本校验 Actions run 的仓库/分支/工作流 ID/触发方式/最新 HEAD，校验两个已封存 ZIP 的 GitHub SHA-256，再逐项核对网页显示、算法包、两份真实浏览器回放的 SHA、入口、策略被实际选中的证据及全收齐、全域覆盖。当前公开 Q3 71、Q4 64122。今后更改证据格式或开发样本，需要一起审查此验证器；私下正式盲测完全不走这条链。这里的自测是本机离线验证，不等于已启用生产。
