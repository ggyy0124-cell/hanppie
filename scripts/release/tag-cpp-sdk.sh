#!/usr/bin/env bash
# Create the annotated C++ SDK release tag on the current origin/master.
#
#   scripts/release/tag-cpp-sdk.sh "<one-line summary>"
#
# The tag is v<MARKETING_VERSION>-<HANPPIE_VERSION>, for example v1.0.0-0.0.14. It is always
# created on origin/master after fetching, never on a local or unmerged commit, and the
# version must already be merged there. Push it afterwards with: git push origin <tag>
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"
summary=${1:?usage: $0 "<one-line summary>"}

git fetch --quiet origin master --tags
target=$(git rev-parse origin/master)
sdk=$(git show "$target:cpp/include/hanppie/hanppie.hpp" | sed -n 's/^#define HANPPIE_VERSION "\(.*\)"$/\1/p')
app=$(git show "$target:version.xcconfig" | sed -n 's/^MARKETING_VERSION = \(.*\)$/\1/p')
[ -n "$sdk" ] && [ -n "$app" ] || { echo "error: cannot read the versions on origin/master" >&2; exit 1; }
tag="v$app-$sdk"

if git rev-parse --quiet --verify "refs/tags/$tag" > /dev/null; then
  echo "error: $tag already exists at $(git rev-list -n 1 "$tag"); bump HANPPIE_VERSION in a PR first" >&2
  exit 1
fi

git tag -a "$tag" "$target" -m "Hanppie C++ SDK $sdk：$summary"
echo "Created $tag at $(git log -1 --format='%h %s' "$target")"
echo "Next: git push origin $tag"
