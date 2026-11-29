#!/usr/bin/env bash
# Makes the mission_planner pictures in docs/USER_MANUAL.md. It runs the
# planner on demo_agenda.txt in a private tmux server 112 columns by 44 rows,
# captures each screen with its colours, and draws the callouts on it with
# termshot.c (the spec under each `render` below says where each one goes).
#
#   docs/figures/mission_planner/make_figures.sh [build-dir]
#
# Needs tmux, a C compiler and rsvg-convert (librsvg). The planner runs
# --offline: it reads the packet database and the SatNOGS hour caches and
# never asks SatNOGS for anything. The plan is a scratch copy, and nothing
# is written but the PNGs here. The pictures show whatever pass, crossings
# and telemetry are current when it runs.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
build=${1:-$repo/build}
root=${FRONTIERSAT_ROOT:-$HOME/FrontierSat}
db=${SSO_PACKET_DB:-$root/packet_db.sqlite}
archive=${SATNOGS_ARCHIVE:-$root/satnogs_archive}

for tool in tmux cc rsvg-convert; do
    command -v "$tool" > /dev/null || { echo "make_figures.sh: needs $tool" >&2; exit 1; }
done
[ -x "$build/mission_planner" ] || { echo "make_figures.sh: no $build/mission_planner" >&2; exit 1; }

work=$(mktemp -d "${TMPDIR:-/tmp}/mp_fig.XXXXXX")
sock=$work/tmux.sock
session=mp_fig
tm() { tmux -S "$sock" "$@"; }
cleanup() {
    tm kill-session -t "$session" 2> /dev/null || true
    rm -rf "${work:?}"
}
trap cleanup EXIT

cc -std=c99 -O2 -Wall -Wextra -o "$work/termshot" "$here/termshot.c"
cp "$here/demo_agenda.txt" "$work/demo_agenda.txt"
mkdir -p "$work/root"

tm -f /dev/null new-session -d -s "$session" -x 112 -y 44 \
    "env TERM=xterm-256color TZ=America/Edmonton FRONTIERSAT_ROOT='$work/root' \
     '$build/mission_planner' '$work/demo_agenda.txt' --offline --db='$db' --archive='$archive'"
tm set -s escape-time 0

# Keys, then a moment for the screen to settle
keys() { tm send-keys -t "$session" "$@"; sleep 0.4; }
screen() { tm capture-pane -p -t "$session"; }
shot() {
    tm capture-pane -e -p -t "$session" > "$work/$1.ans"
    tm capture-pane -p -t "$session" > "$work/$1.txt"
}

# The passes and crossings take a few seconds to work out
for _ in $(seq 120); do
    screen | head -1 | grep -q 'uplink [0-9]' && break
    sleep 0.5
done
screen | head -1 | grep -q 'uplink [0-9]' || { echo "make_figures.sh: the planner found no uplink pass" >&2; exit 1; }

# Plan tab: select the MPI run, snap it to the first aurora-N crossing, centre on it
keys j j t
keys Enter
keys g
shot plan
# Editing it, on its Pointing field
keys e j j j j j j j j j j j j j j j j
shot editing
keys Escape
# The crossing picker
keys t
shot snap
keys Escape
# The command picker, filtered
keys c
tm send-keys -t "$session" -l _set_
sleep 0.4
shot command
keys Escape
keys 1
shot status
# Agenda, paged on to the first line with a finding
keys 3
for _ in $(seq 10); do
    screen | sed -n '4,42p' | grep -q '^│ [✖▲]' && break
    keys NPage
done
shot agenda
agenda_name=$(screen | sed -n 3p | grep -o '[0-9-]*T[0-9]*L_agenda\.txt')
keys 4
shot findings
keys q y

# MP_FIG_KEEP=<dir> keeps the screens as plain text there, each line
# numbered by its row, for placing the callouts below
if [ -n "${MP_FIG_KEEP:-}" ]; then
    mkdir -p "$MP_FIG_KEEP"
    for f in "$work"/*.txt; do
        awk '{ printf "%2d|%s\n", NR - 1, $0 }' "$f" > "$MP_FIG_KEEP/$(basename "$f")"
    done
fi

render() {
    local name=$1 capture=$2
    cat > "$work/$name.spec"
    "$work/termshot" "$work/$capture.ans" "$work/$name.spec" > "$work/$name.svg"
    rsvg-convert -z 2 "$work/$name.svg" -o "$here/$name.png"
    echo "$here/$name.png"
}

render overview plan << 'EOF'
row|0|numl|Top bar: the plan, the uplink pass, its findings, when the satellite was last heard, and how full its queue will be
row|1|numl|Tabs, switched with the keys 1 to 4
box|2|0|16|111|numl|Timeline: passes, sunlight, target regions, and what the plan does to each subsystem
box|17|0|42|43|numl|Activities: the plan's building blocks, in order
box|17|44|42|111|num|The selected activity: the commands it sends, then its fields; PgUp and PgDn scroll it
row|43|numl|Keys: this tab's at the left, those that work on every tab at the right (? lists them all)
EOF

render topbar plan << 'EOF'
crop|0|0|1|111
segment|demo_agenda.txt|numt|The agenda the plan is kept in; ● while it has unsaved changes
segment|uplink|numt|The uplink pass: AOS to LOS in UTC, then AOS in local time
segment|✖|numt|Errors (✖) and warnings (▲) in the plan, listed in the Findings tab
segment|heard|numt|Time since anything was last heard from the satellite, here or on SatNOGS: green under 3 h, amber under 12 h, red beyond
segment|queued|numt|Entries the satellite's queue of 750 will hold (this agenda's timed lines, plus what the last beacon reported queued if it is under 6 h old), and the time the agenda takes to send
span|1 Status|4 Findings|numb|The tabs
EOF

render timeline plan << 'EOF'
crop|2|0|16|111
span|Timeline|12 h|numt|The time at the centre (▼ in the frame), UTC and local, and the width shown: h and l pan, + and - zoom, g centres on the selected activity
row|3|numl|Hours, UTC; ◆ marks now when it is in view
row|4|numl|Passes over the station; the uplink pass in its own colour
row|5|numl|Sunlight: a line in sun, ▒ penumbra, █ Earth's shadow
box|6|1|8|110|numl|Crossings of the auroral oval, the cusp and the STEVE band: a top-half mark for the north, a bottom-half mark for the south
box|9|1|14|110|numl|What the plan does to each subsystem: █ running, ░ powered or in the background, ▼ a single command; the selected activity's marks are highlighted
EOF

render activities plan << 'EOF'
crop|17|0|26|43
box|20|3|20|42|numl|The selected one (j and k); J and K move it
box|24|1|24|1|numb|Its worst finding: ✖ error, ▲ warning
box|18|2|24|2|numb|The colour of its timeline lane
box|18|5|24|19|numb|Number and kind, in plan order
box|18|22|24|29|numb|When it first acts, UTC
box|18|31|24|42|numb|Its main setting
EOF

render detail plan << 'EOF'
crop|17|44|42|111
box|17|47|17|55|numt|Its number and kind
box|18|46|19|110|numl|What this kind of activity does
box|20|46|25|110|numl|The commands it sends, in the order they run, with when each runs
box|27|46|40|110|numl|Its fields; a value changed from the default stands out. e edits them
box|34|46|34|110|numl|With a Length (30 s by default), Stop follows from Start
box|35|46|35|110|numl|Where t snapped it: the crossing, its entry and exit
box|41|46|41|110|numl|More below: PgDn and PgUp scroll the pane
EOF

render editing editing << 'EOF'
crop|17|0|43|111
find|editing|1|numt|The pane while it is being edited
box|36|45|36|110|numl|The field being changed; j and k move between fields
box|40|46|41|110|numl|What the field means and the values it takes
row|43|numl|Enter changes the field, Space toggles a yes/no one, Esc ends editing
EOF

render snap snap << 'EOF'
crop|10|5|32|106
box|10|6|10|13|numt|Region and hemisphere of the target
box|10|16|10|54|numt|Entry and exit, UTC, and entry in local time
box|10|56|10|60|numt|Time in the region, minutes:seconds
box|10|63|10|73|numt|Time in Earth's shadow during it
box|10|76|10|83|numt|Magnetic local time
box|10|86|10|98|numt|Quasi-dipole latitude at entry and exit
EOF

render command command << 'EOF'
crop|2|2|41|109
span|Telecommands|)|numt|The firmware the list comes from, and how many match
find|filter _set_|1|numl|Type to filter by name; Backspace takes a letter off
box|4|4|32|51|numl|Telecommand name
box|4|53|32|68|numt|Number of arguments and their types (the key to the letters is at the foot; … where the list is cut short)
box|4|70|32|107|numt|Readiness: routine plain, expert or testing amber, ground-only or high-risk red
row|40|numl|Enter puts the command in a Telecommand activity and opens it for its arguments
EOF

render status status << 'EOF'
crop|2|0|42|111
row|3|numl|SatNOGS network: the newest observation with frames in the cached hourly listings
row|4|numl|The newest beacon decoded at this station
row|5|numl|The newest beacon decoded from SatNOGS frames, in the packet database
row|6|numl|How much of the SatNOGS listings is cached; r fetches the last two hours
box|10|1|15|110|numl|The latest beacon: state, battery, solar power, uptime and last reboot, the telecommand queue, clock offset, GNSS and MPI
box|19|1|27|110|numl|Packets in the last 24 hours, here and from SatNOGS, and telecommands sent
box|29|1|39|110|numl|Beacon values over 24 hours: min, max, last, and hourly means as a sparkline
EOF

render agenda agenda << EOF
crop|2|0|42|111
span|$agenda_name|timed|numt|The agenda w saves, named for the uplink AOS in local time; its lines, and how many have an execution time
box|3|2|41|6|numb|Line number; ✖ or ▲ marks a line with a finding
box|3|8|41|23|numb|When it runs, UTC and local; arrival means as soon as it arrives
box|3|25|41|110|numb|The line as sent: the command bright, its tags dim, Random copies all dim
EOF

render findings findings << 'EOF'
crop|3|1|8|110
box|3|2|5|10|numt|Severity: danger, error, warning or note
box|3|12|5|29|numt|The check that found it
box|3|31|5|44|numt|The activity it comes from (Enter goes there), or the agenda as a whole
box|3|46|5|54|numt|When the line runs
box|3|56|5|110|numt|What is wrong
findrow|camera file|2|numl|The selected finding in full
EOF
