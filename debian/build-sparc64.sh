#!/bin/sh
# SPDX-License-Identifier: LGPL-2.1-or-later
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
project=$(dirname "$here")
workspace=$(dirname "$project")
keydir=$(mktemp -d /tmp/ifd-blade-sbuild.XXXXXX)
trap 'rm -rf "$keydir"' EXIT HUP INT TERM
gpg --batch --no-default-keyring --keyring /usr/share/keyrings/debian-ports-archive-keyring.pgp \
    --armor --export > "$keydir/ports.asc"
[ -s "$keydir/ports.asc" ]
SBUILD_CONFIG="$here/sbuild-cross.conf" BLADE_SBUILD_BUILD_ARCH=amd64 \
    "$workspace/packages/debian/build-from-git.sh" "$project" --profiles=cross \
    --build-env-var=DEB_BUILD_OPTIONS=parallel=40 \
    '--extra-repository=deb [arch=sparc64] http://ftp.ports.debian.org/debian-ports unstable main' \
    --extra-repository-key="$keydir/ports.asc" "$@"
