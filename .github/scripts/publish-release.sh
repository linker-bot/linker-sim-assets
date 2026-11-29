#!/usr/bin/env bash
# Publish the distribution artifact downloaded by this tag's CI run.
set -euo pipefail
cd dist
sha256sum --check SHA256SUMS

tag=${GITHUB_REF_NAME:?}
release_commit=$(gh api "repos/$GITHUB_REPOSITORY/commits/$tag" --jq .sha)
if [[ $release_commit != "${GITHUB_SHA:?}" ]]; then
    echo "Tag $tag no longer points to the tested commit." >&2
    exit 1
fi

scratch=$(mktemp -d)
trap 'rm -rf "$scratch"' EXIT
marker="<!-- linker-lw-v0 $GITHUB_SHA -->"

if ! gh release view "$tag" --json isDraft,assets,body > "$scratch/release.json"; then
    cat > "$scratch/notes.md" <<EOF
LW-v0 workstation assets for MuJoCo and Isaac Lab. The wheel and source distribution below were built together. Both MuJoCo test jobs validated their checksums and loaded the installed wheel. See the [changelog](https://github.com/$GITHUB_REPOSITORY/blob/$GITHUB_SHA/CHANGELOG.md) for model and compatibility changes.

LW-v0 工作站资产供 MuJoCo 和 Isaac Lab 使用。下方的 wheel 与源码分发包来自同一次构建。两个版本的 MuJoCo 测试均校验了分发包的摘要，并加载了已安装的 wheel。模型与兼容性变更见上方更新日志。

Download the distributions and SHA256SUMS together, then run \`sha256sum --check SHA256SUMS\` to verify them. 下载两个分发包和 SHA256SUMS 后，可用同一条命令验证文件。

$marker
EOF
    gh release create "$tag" --verify-tag --draft --title "LW-v0 assets $tag" --notes-file "$scratch/notes.md"
    gh release view "$tag" --json isDraft,assets,body > "$scratch/release.json"
fi

# A retry may find an earlier draft or the already published release.
# Only resume this workflow's own release and never replace existing bytes.
if ! jq -e --arg marker "$marker" '.body | contains($marker)' "$scratch/release.json" > /dev/null; then
    echo "A separately managed release already exists for $tag." >&2
    exit 1
fi
draft=$(jq -r .isDraft "$scratch/release.json")
for file in *.whl *.tar.gz SHA256SUMS; do
    if jq -e --arg name "$file" 'any(.assets[]; .name == $name)' "$scratch/release.json" > /dev/null; then
        gh release download "$tag" --pattern "$file" --dir "$scratch"
        cmp "$file" "$scratch/$file"
    elif [[ $draft == true ]]; then
        gh release upload "$tag" "$file"
    else
        echo "Published release $tag is missing $file." >&2
        exit 1
    fi
done
if [[ $draft == true ]]; then
    gh release edit "$tag" --verify-tag --draft=false
fi
