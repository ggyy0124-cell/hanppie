---
name: release-cpp-sdk
description: Release a new version of the Hanppie C++ SDK (cpp/) — bump HANPPIE_VERSION, tag the merge commit on master, and publish the GitHub release with hanppie.h and classroom.html. Use when asked to publish, release or tag a C++ SDK version (发版、发布新版本、打标签).
---

# 发布 C++ SDK

C++ SDK 的版本只在 `cpp/include/hanppie/hanppie.hpp` 的 `HANPPIE_VERSION` 里维护。标签名是 `v<MARKETING_VERSION>-<HANPPIE_VERSION>`（如 `v1.0.0-0.0.14`），带后缀的标签不会触发 App 的 `release.yml`。仓库是 fork，`gh` 的默认仓库不是它，所有 `gh` 命令都带 `-R ggyy0124-cell/hanppie`。

## 1. 版本号随改动一起合入

在改动的 PR 里同时修改：

- `cpp/include/hanppie/hanppie.hpp` 的 `HANPPIE_VERSION`
- `cpp/README.md` 中出现的版本号（`grep -n "<旧版本>" cpp/README.md`）
- 如果改了课堂样例：运行 `python3 cpp/tools/generate_classroom_samples.py` 重新生成 `cpp/examples/classroom.html`

PR 的检查以 `scripts/check-cpp.sh` 和 CI 为准。合并由 yvonluo 或其指定的人完成。

## 2. 合并后在 master 上打标签

不要在 PR 分支或本地提交上打标签，也不要手写 `git tag`。用脚本，它会先 fetch，只在 `origin/master` 上创建注释标签，版本已有标签时拒绝：

```bash
scripts/release/tag-cpp-sdk.sh "<一句话说明本版改动>"
git push origin <脚本输出的标签名>
```

过去几次把标签打在了未合并的提交上，事后移标签需要强推。脚本就是为了避免这个问题。

## 3. 发布 Release

从标签对应的提交生成附件。以下命令在 Linux/macOS 上执行；在 Windows 上用 Git Bash，并把 `python3` 换成 `python`（`python3` 可能指向 Microsoft Store 的占位程序）：

```bash
git switch --detach <标签名>
python3 cpp/tools/amalgamate.py cpp/build/release/hanppie.h
(cd cpp/build/release && sha256sum hanppie.h > hanppie.h.sha256)
gh release create <标签名> -R ggyy0124-cell/hanppie --title "Hanppie C++ SDK <版本>" --notes-file <说明文件> \
  cpp/build/release/hanppie.h cpp/build/release/hanppie.h.sha256 cpp/examples/classroom.html
git switch master
```

说明分「更新」和「验证」两节，写清哪些已在真机确认、哪些只在模拟或编译层面验证，证据链接到 `docs/records/`。`amalgamate.py` 只接受一个输出路径参数。

## 4. 发布后

- `gh release view <标签名> -R ggyy0124-cell/hanppie` 确认三个附件都在。
- 课堂网页更新由 UbuntuStatic 的运维 agent 负责，把 release 链接发给它。
