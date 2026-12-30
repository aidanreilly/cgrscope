#!/bin/sh
# Removes what install.sh put in place. Use the same PREFIX you installed with.
set -eu
prefix=${PREFIX:-$HOME/.local}
rm -f "$prefix/bin/cgrscope" \
      "$prefix/share/icons/hicolor/scalable/apps/cgrscope.svg" \
      "$prefix/share/applications/cgrscope.desktop"
echo "Removed cgrscope from $prefix"
