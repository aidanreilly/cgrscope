#!/bin/sh
# Installs cgrscope, its icon and its app launcher for the current user.
# Run it from the unpacked release, or from the source tree to build first.
# Set PREFIX to install somewhere other than ~/.local.
set -eu

here=$(cd "$(dirname "$0")" && pwd)
prefix=${PREFIX:-$HOME/.local}

if [ -x "$here/cgrscope" ]; then
    bin=$here/cgrscope
else
    cargo build --release --manifest-path "$here/Cargo.toml"
    bin=$here/target/release/cgrscope
fi

install -Dm755 "$bin" "$prefix/bin/cgrscope"
install -Dm644 "$here/assets/cgrscope.svg" "$prefix/share/icons/hicolor/scalable/apps/cgrscope.svg"
install -Dm644 "$here/assets/cgrscope.desktop" "$prefix/share/applications/cgrscope.desktop"
# Desktop sessions often lack ~/.local/bin in PATH, so point the launcher at the full path.
sed -i "s|cgrscope \|\||'$prefix/bin/cgrscope' \|\||" "$prefix/share/applications/cgrscope.desktop"

command -v update-desktop-database >/dev/null && update-desktop-database -q "$prefix/share/applications" || true
command -v gtk-update-icon-cache >/dev/null && gtk-update-icon-cache -qtf "$prefix/share/icons/hicolor" || true

echo "Installed cgrscope to $prefix/bin"
case ":$PATH:" in
    *":$prefix/bin:"*) ;;
    *) echo "Add $prefix/bin to your PATH to run cgrscope from a terminal." ;;
esac
