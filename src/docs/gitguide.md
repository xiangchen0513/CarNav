# CarNav 代码同步规范

NUC 和笔记本各自使用独立的 Git 工作区，通过同一个远端交换提交。笔记本仅阅读时无需安装 ROS。若通过 VS Code Remote SSH 编辑 NUC 文件，改动就在 **NUC 工作区**，不是笔记本的本地副本；每次先用 `git rev-parse --show-toplevel` 和 `git status -sb` 确认位置。

## 首次接入云端

1. 确认仓库地址、可见性及资源分发权限（例如权重、第三方模型）。检查 `git remote -v`、`git branch --show-current`、`git status --short`，不要假定已有 `origin` 或分支一定叫 `main`。
2. **先决定是否发布旧历史。** 忽略文件或在新提交中删除它，不会清除祖先提交中的地图、rosbag 和其他旧资料。如果它们不应上云，不要推送旧分支、标签或镜像。建议先把本机整理好的源码提交为一个本地基线，再用 `git archive HEAD` 将**该提交的文件**导出到另一个空目录，检查后在那里初始化新仓库、建立首个提交。原 NUC 仓库留作备份；以后同步使用这份新历史的克隆，不要把旧历史合并进来。`git archive` 不含未提交文件；已跟踪但后来才写入忽略规则的文件仍会被导出。
3. 如果选择发布完整历史，须先审核历史内容。若远端为空，在**决定发布的工作区**设置 `git remote add origin <仓库地址>`（仅限尚未配置时），审阅首个提交后用 `git push -u origin HEAD` 建立上游。若远端已有提交，先克隆和比较，勿强推覆盖。
4. 笔记本用 `git clone <仓库地址> CarNav` 获取自己的副本。实车与仿真可放在两个并列目录，不要把一个仓库直接复制到另一个仓库的受控目录中。

## 日常：先拉取，再修改，再交接

以下命令用于已设置上游的共享分支，两台机器做法相同。示例路径请替换成这一轮实际修改的文件。

```bash
git status -sb
git pull --ff-only                       # 工作区干净时执行
# 编辑并完成与改动相应的检查
git diff
git add -- src/docs/gitguide.md          # 示例；按文件暂存，删除或移动也要核对
git diff --cached --stat
git diff --cached                       # 确认没有本机配置、数据或无关改动
git commit -m "docs: 更新实车同步说明"
git push
git status -sb
```

另一台机器先 `git pull --ff-only`，再用 `git rev-parse HEAD` 核对交接的提交号。不要用整目录覆盖来解决不一致。NUC 的工作区或 symlink 安装可能被运行中的节点使用：先停车、停止相关任务，再切分支或更新实车代码。

**有本地修改或出现分叉时**：不要继续覆盖。先用 `git status` 和 `git diff` 检查，必要时在独立工作分支保存自己的修改。若 `pull --ff-only` 失败或 push 被拒绝，用 `git fetch origin` 和 `git log --oneline --graph --left-right HEAD...@{u}` 查看双方提交；在工作分支合并或变基、解决冲突并复核后，再合入共享分支。不要对共享分支强推，也不要用 `reset --hard` 丢弃另一台机器的工作。

## 同步边界

- 提交源码、launch、受控配置和标定、模型描述、接口与操作文档。默认排除范围见[根目录 .gitignore](../../.gitignore)。不提交工作区构建产物、日志、现场地图、debug bag、凭据或个人随记；第三方权重与模型按分发权限单独判断。
- RealSense 上游不是本仓库的子模块。切换上游版本时更新 [realsense.repos](../robot/camera/camera_ros2/realsense.repos)；不要只改被忽略的本机源码却不记录来源。
- **实车与仿真同步接口，不同步构建环境。** 修改动作、反馈、坐标系、单位或标定时，在同一实车提交中更新[接口基线](实车能力与遮挡抓取实验基线.md)；随后在仿真仓库记录所对照的实车提交号及适配改动。区分“源码已改变”和“已在实车验证”，不要把未测试的变化写成验证结果。
