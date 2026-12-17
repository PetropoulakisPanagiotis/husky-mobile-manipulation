# Use a local CMake for a simulation build

Use the system CMake unless a build reports a specific version requirement.
A local installation lets you try another version without replacing
`/usr/bin/cmake`. Check the package's CMake requirements first.

## Install a Linux release in your home directory

Choose a compatible stable version from the
[official CMake releases](https://github.com/Kitware/CMake/releases).
Use a release with a Linux archive for your architecture and a SHA-256
checksum file. Enter the version without the leading `v` when prompted.

```bash
read -r -p "CMake version (major.minor.patch): " CMAKE_VERSION
(
  set -euo pipefail
  [[ "$CMAKE_VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || exit 2
  ARCH="$(uname -m)"
  case "$ARCH" in x86_64|aarch64) ;; *) echo "Choose a release for $ARCH manually." >&2; exit 2 ;; esac
  CMAKE_DIR="$HOME/.local/opt/cmake-$CMAKE_VERSION"
  ARCHIVE="cmake-${CMAKE_VERSION}-linux-${ARCH}.tar.gz"
  CHECKSUMS="cmake-${CMAKE_VERSION}-SHA-256.txt"
  URL="https://github.com/Kitware/CMake/releases/download/v${CMAKE_VERSION}"

  TMP_DIR="$(mktemp -d)"
  trap 'rm -rf -- "$TMP_DIR"' EXIT
  cd "$TMP_DIR"
  curl -fLO "$URL/$ARCHIVE"
  curl -fLO "$URL/$CHECKSUMS"
  awk -v file="$ARCHIVE" '$2 == file' "$CHECKSUMS" | sha256sum --check --strict

  mkdir -p "$HOME/.local/opt"
  mkdir "$CMAKE_DIR"
  tar -xzf "$ARCHIVE" -C "$CMAKE_DIR" --strip-components=1
  "$CMAKE_DIR/bin/cmake" --version
)
```

The installer stops if the destination already exists. In that case, check
the existing executable before using it. The checksum comparison detects a
download mismatch. Both files come from the same release.

## Rebuild with the selected backend

Start at the root of `husky-mobile-manipulation` in a clean build terminal.
Keep the same shell as above or set `CMAKE_VERSION` to the installed version.
Verify the selected executable before building.

```bash
export PATH="$HOME/.local/opt/cmake-${CMAKE_VERSION:?Set the local CMake version}/bin:$PATH"
hash -r
command -v cmake
cmake --version
```

Follow the [installation order](../installation_scripts/README.md#backend-selection)
for your simulator. For example, after preparing Fortress and the common
tools, run script 04 with the local CMake on `PATH`.

```bash
bash documentation/installation_scripts/04_build_husky_workspace.sh --backend gazebo --test
```

Use `--backend mujoco` or `--backend all` for builds that include MuJoCo.
If the affected package belongs to the MuJoCo overlay, rerun script 05 with
the override before script 04. For [MOLA](../../ros2_ws/src/autonomy/mola/mola_build.md),
use its separate build procedure in a fresh Humble-only shell with the
override active. Preserve the `--with-navigation` and `--with-pick-place`
options you originally selected for script 04.

Script 04 forces CMake configuration and keeps the selected backend's build,
install and log directories separate. If the build still uses an old cache,
inspect the affected package under `build/<backend>` in the relevant
workspace. Keep source files and previous build artifacts separate.

## Return to the system version

Open a fresh terminal without the override and verify the selected version
again. Reconfigure affected packages after switching versions.

```bash
command -v cmake
cmake --version
```
