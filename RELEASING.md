# 发布流程（RELEASING）

本仓库的发布链路与 [rcf_ros2](https://github.com/robot-control-frame/rcf_ros2) 完全一致：

```
源码仓（本仓库） --bloom-release--> rcf_mujoco-release 仓 --rosdistro PR--> build.ros2.org --编译--> apt
```

**发布前提**：`rcf_ros2` 的二进制包已经进入 `packages.ros.org`。`rcf_mujoco_hardware` 依赖
`rcf_common` / `rcf_hardware_interface` / `rcf_joint_limits_interface` / `rcf_transmission_interface`，
在其 deb 可安装之前不要发布，否则用户与 CI 都必须从源码构建。

## 一次性准备

1. 创建 `robot-control-frame/rcf_mujoco-release` 仓库（空仓库即可，bloom-release 会推打包分支与 tag）。
2. 在本仓库的 GitHub Secrets 中配置 `RELEASE_TOKEN`：classic PAT，勾选 `repo` 权限，
   用于推送 release 分支、创建 PR、推送 tag，以及推送 `rcf_mujoco-release` 仓。
3. 确认 `package.xml` 中的版本号、维护者邮箱与仓库 URL 正确，`CHANGELOG.rst` 已存在。

## 发布步骤（CI 方式）

1. **准备版本**：Actions → `prepare-release` → Run workflow，选择 `minor` 或 `patch`。
   它会生成 `CHANGELOG`、升版本号，把提交推到一个 `release/vX.Y.Z` 分支并自动创建
   指向 `main` 的 PR，同时推送 tag `vX.Y.Z`。`main` 有分支保护，**不能**直接 push。
   推送 tag **不会**直接发版。
2. **合并 PR**：审查并合并这个 `release/vX.Y.Z` PR。合并后 `main` 上的版本号与 tag 一致。
3. **建 Release**：GitHub → Releases → Draft a new release → 选择 tag `vX.Y.Z` → Publish。
   Publish 会触发 `release` workflow，在 `ros:jazzy` 容器里用 `scripts/bloom_release.py`
   把三个包的打包文件推到 `rcf_mujoco-release`。
4. **更新 rosdistro**：向 [rosdistro](https://github.com/ros/rosdistro) 提交 PR，
   在 `jazzy/distribution.yaml` 中新增/更新 `rcf_mujoco` 条目，`release.version` 填 `X.Y.Z-1`。
   PR 合并后 build.ros2.org（旧 build.ros.org 已停用）才会出包。
5. **确认出包**：等待 build.ros2.org 编译完成，检查 `packages.ros.org` 索引里出现
   `ros-jazzy-rcf-mujoco` / `ros-jazzy-rcf-mujoco-hardware` / `ros-jazzy-rcf-mujoco-demo`。

## main 分支保护

`main` 已开启分支保护（管理员同样受限）：

- 只能通过 Pull Request 合并，禁止直接 `git push`；
- 禁止 force push 与删除分支；
- 合并不需要外部批准（`required_approving_review_count = 0`），自己开的 PR 可以直接合并。

因为是 PR-only，`prepare-release` 不再把提交推到 `main`，而是推 `release/vX.Y.Z` 分支 + 建 PR。

## 发布步骤（本地方式）

```bash
# 1. 准备版本（等价于 prepare-release）：升版本 + CHANGELOG，然后走分支 + PR
catkin_prepare_release --bump minor --no-push -y -t v
git checkout -b release/vX.Y.Z && git push origin release/vX.Y.Z
gh pr create --base main --title "chore(release): vX.Y.Z" --fill

# 2. 合并 PR 后，手动跑 bloom-release（需要 release 仓可推）
bloom-release --rosdistro jazzy --track jazzy rcf_mujoco \
  --edit  # 按提示填写版本与 tag

# 3. 更新 rosdistro 的 release.version 后等待出包
```

首次登记到 rosdistro 时使用 `--new-track`，后续版本不要加该参数（否则会覆盖已有 track 配置）。

## 常见问题

| 现象 | 原因与处理 |
| --- | --- |
| `The release track 'jazzy' is not yet initialized` | 首次发布漏了 `--new-track` |
| bloom 报版本号与 tag 不匹配 | `package.xml` 的 `<version>` 必须等于 tag 去掉 `v` |
| release 仓里没有 `release/jazzy/...` tag | bloom-release 没跑完，或 PAT 无权限推送 |
| rosdistro PR 合并后仍然没有 deb | 检查 build.ros2.org 上对应 job 的构建日志；常见原因是 rosdep key 缺失 |
| `main` push 被拒绝（`protected branch`） | 分支保护已开启，改走 PR 合并 |
| `rosdep install` 报 unknown key | 依赖没有在 `rosdep/base.yaml` 中登记，需要在 rosdistro PR 里补 `rosdep` 条目 |

## 校验

`check-release-sync`（可选，复制自 rcf_ros2）每天比对仓库最新 tag 与 rosdistro 中的
`release.version`，两者不一致时开 issue 提醒。首次出包后建议启用。
