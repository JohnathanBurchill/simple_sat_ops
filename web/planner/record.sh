#!/usr/bin/env bash
# Gather the operations record for the planner's departures board:
#   dist/record.txt  every agenda in the pass folders of
#                    $FRONTIERSAT_ROOT/Operations (yyyymmdd/hhmmLT/), each
#                    after a "#= <path>" line, with only its commands, its
#                    uplink pass and its summary
#   dist/tles.txt    every FrontierSat element set in $FRONTIERSAT_ROOT/TLEs
#                    and in the packet database's tle table (which has two
#                    or three a day where the folder has gaps), for the
#                    orbit of an old week
# A file is rewritten only when it changes. serve.sh runs this every minute;
# the GitHub Pages build never does, so the record stays on this machine.
set -euo pipefail
cd "$(dirname "$0")"
root=${FRONTIERSAT_ROOT:-$HOME/FrontierSat}
norad=69015
out=dist
mkdir -p "$out"

keep() { if cmp -s "$1" "$2"; then rm -f "$1"; else mv "$1" "$2"; fi; }

ops=$root/Operations
if [ -d "$ops" ]; then
    tmp=$out/record.txt.new
    for f in "$ops"/[0-9]*/[0-9]*LT/*agenda*.txt; do
        [ -f "$f" ] || continue
        # A pass folder keeps the versions of its agenda; one named so was
        # never sent
        case $f in *NOT_SENT*) continue ;; esac
        echo "#= ${f#"$ops"/}"
        awk '{ sub(/\r$/, "") }
             /^[[:space:]]*$/ { next }
             /^# (Uplink pass AOS|Summary):/ { print; next }
             /^[[:space:]]*#/ { next }
             { print }' "$f"
    done > "$tmp"
    keep "$tmp" "$out/record.txt"
fi

tles=$root/TLEs
db=$root/packet_db.sqlite
if [ -d "$tles" ] || [ -f "$db" ]; then
    tmp=$out/tles.txt.new
    # Each element set once, whichever files carry it
    {
        cat "$tles"/*.tle "$tles"/*/*.tle 2>/dev/null || true
        if [ -f "$db" ] && command -v sqlite3 >/dev/null; then
            sqlite3 -readonly "$db" "SELECT line1 || char(10) || line2 FROM tle WHERE catalog_number = $norad" 2>/dev/null || true
        fi
    } | awk -v id="$norad" '
        { sub(/\r$/, "") }
        /^1 / && substr($0, 3, 5) + 0 == id { l1 = $0; next }
        /^2 / && substr($0, 3, 5) + 0 == id && l1 != "" { if (!seen[l1]++) print l1 "\n" $0 }
        { l1 = "" }' > "$tmp"
    keep "$tmp" "$out/tles.txt"
fi
