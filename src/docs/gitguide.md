# Git 日常维护

实车仓库：`https://github.com/xiangchen0513/CarNav.git`（私有）。本地分支为 `clean-master`，跟踪远端 `origin/master`。在 NUC 或笔记本操作前，先确认当前目录是 CarNav 仓库，不要在 Isaac Sim 仓库里执行这些命令。

## 同步实车代码

开始工作前检查并快进同步：

```bash
git rev-parse --show-toplevel
git status -sb
git pull --ff-only
```

有未提交改动时不要 pull 覆盖；先检查并提交，或妥善保存到自己的分支。

## 提交并推送

完成代码和必要测试后，只暂存本次相关文件：

```bash
git status -sb
git diff
git add -- <本次修改的文件或目录>
git diff --cached --stat
git diff --cached
git commit -m "简短说明本次改动"
git push
git status -sb
```

检查暂存区，避免把地图、rosbag、构建产物、凭据或无关实验数据加入提交。不要用 `git add -f` 绕过忽略规则，除非确认该文件应进入版本管理。

## 实车与仿真接口交接

1. 实车接口、单位、坐标系、反馈或标定有变化时，先在 CarNav 提交对应代码和文档，再推送。
2. 记录实车提交号：`git rev-parse HEAD`。
3. 在仿真仓库的接口说明或适配记录中注明该提交号、对应接口、仿真侧变更及尚未实测的差异。实车仓库与仿真仓库分别提交、分别推送，不要嵌套或复制 Git 仓库。
4. 笔记本上的 CarNav 工作副本用相同的 pull/commit/push 流程同步。VS Code Remote SSH 修改的是 NUC 上的工作区，不等于笔记本本地副本已同步。

若 `git pull --ff-only` 或 `git push` 因分支分叉而失败，先停止操作，用 `git status -sb`、`git fetch origin` 和 `git log --oneline --graph --left-right HEAD...@{u}` 检查差异；不要强推、重置或覆盖另一端的提交。
