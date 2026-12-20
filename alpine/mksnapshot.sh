#!/bin/sh
# Source snapshot of this repository's working tree for the APKBUILDs in
# alpine/gx6605s: gx6605s-linux-<version>.tar.gz with the tracked files and
# the new ones git doesn't ignore, reproducible (sorted, fixed time/owner;
# the time is the start of that day in UTC+14, never in the future).
#   alpine/mksnapshot.sh [version (default: today, YYYYMMDD; a second one
#                        that day: YYYYMMDD.1)] [output dir]
# The APKBUILDs fetch it from the build machine's distfiles directory
# (or find it in abuild's SRCDEST).
set -e
cd "$(dirname "$0")/.."
v=${1:-$(date +%Y%m%d)}
out=${2:-.}/gx6605s-linux-$v.tar.gz
git ls-files -co --exclude-standard | sort |
	tar --create --file=- --files-from=- --transform "s|^|gx6605s-linux-$v/|" \
		--mtime="$(echo $v | sed 's/^\(....\)\(..\)\(..\).*/\1-\2-\3/') 00:00 +14" \
		--owner=0 --group=0 --numeric-owner --mode=u+rw,go+r,go-w |
	gzip -9 -n > "$out"
echo "$out"
