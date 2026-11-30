# Asset releases · 资产发布

The `linker-lw-v0` data package is distributed through this repository. A version tag such as `v1.0.1` must match the version in [pyproject.toml](../pyproject.toml). Update the [changelog](../CHANGELOG.md) before tagging.

`linker-lw-v0` 数据包通过本仓库分发。版本标签（如 `v1.0.1`）需与 [pyproject.toml](../pyproject.toml) 中的版本一致。打标签前更新[变更记录](../CHANGELOG.md)。

## What runs · 验证与发布

1. CI checks documentation links, builds the sdist and wheel with `uv build`, and records SHA-256 for both files. 文档链接、源码分发包、wheel 和两个文件的摘要均由 CI 处理。
2. MuJoCo 3.17.0 and 4.0.1 jobs verify both checksums, install the same wheel, run the regression suite and load the [headless example](../examples/load_lw_v0.py). 两个环境校验并安装同一份构建产物，运行回归测试与无显示器示例。
3. A new upstream `v*` tag that includes the [release workflow](../.github/workflows/ci.yml) publishes the verified wheel, sdist and `SHA256SUMS` on GitHub Releases once both MuJoCo jobs pass. The link check does not hold the release, because it depends on external sites. Pull requests, branch pushes and manual checks only run validation. 包含发布流程的新版本标签在两个 MuJoCo 测试通过后发布这三个附件；链接检查依赖外部网站，不阻塞发布。PR、分支推送和手动运行仅做验证。

If uploading is interrupted, rerun the failed release job in the same workflow run. It resumes its draft and compares existing files before publishing. 若上传中断，在同一次工作流运行中重试失败的发布任务，任务会核对已有文件并继续上传。
