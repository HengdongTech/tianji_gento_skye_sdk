#!/usr/bin/env bash
# Materialize the tested sources in a new directory. Leave the shared WBC tree alone.
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd "$here/../../.." && pwd)
src="$repo/wbc_alg"
logs="$repo/work/orin_wbc/reach570_three_live/logs"
test -d "$logs/data"
out=$(mktemp -d "${TMPDIR:-/tmp}/reach570.XXXXXXXX")
out=$(cd "$out" && pwd)
mkdir -p "$out/wbc_alg/cpp" "$out/frozen"
cp -r "$src"/{*.py,urdf} "$out/wbc_alg/"
cp "$src/cpp"/{*.cpp,*.hpp,*.py,*.sh,CMakeLists.txt} "$out/wbc_alg/cpp/"
for item in SDK scripts 控制器; do ln -s "$repo/$item" "$out/$item"; done
ln -s "$logs/data" "$out/data"
cd "$out"
if ! sha256sum --check --status "$here/deployed.sha256"; then
    # Only an unmodified baseline or the exact integrated sources are accepted.
    patch --batch --forward --fuzz=0 -p1 < "$here/integration.patch" >&2
fi
sha256sum --check --quiet "$here/deployed.sha256" >&2

# Reconstruct the earlier Flip71 / all-motion batch revision for comparison.
batch="$repo/sim/all_motion"
while read -r digest file; do
    case "$file" in
        *.cpp|*.hpp) cp "wbc_alg/cpp/$file" frozen/ ;;
        *.py) cp "wbc_alg/$file" frozen/ ;;
        *) echo "Unexpected manifest entry $file" >&2; exit 1 ;;
    esac
done < "$batch/frozen.sha256"
cp "$batch/frozen.sha256" frozen/sources.sha256
(
    cd frozen
    patch --batch --forward --fuzz=0 -p1 < "$batch/flip71-v1.patch" >&2
    sha256sum --check --quiet sources.sha256 >&2
)
printf '%s\n' "$out"
