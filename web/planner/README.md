# Web mission planner

`mission_planner` in a browser: right-click a week-long timeline of
FrontierSat's passes over RAO, the Earth's shadow and the auroral regions
to add activities there; edit them; check the agenda; save it; download
the team's sheet; and preview the picture to post for approval.

**3D orbit** (or `O`) swaps the timeline for a globe with the track over
it, for the timeline's window: right-click the track to add an activity
there, at the time rounded to the snap chosen above it (30 s to 30 min
on the clock, or half orbits, orbits and days from the uplink pass's
LOS), and shift-drag an activity's marker to move it along the track.
Scrolling zooms in on what is under the pointer; the `ORBITS` slider
shows 1 to 15 orbits at once. The globe is NASA's Blue Marble
(`assets/nasa_blue_marble_2048.png`, the desktop viewers' map), lit for
the time under the pointer.

**Departures** (or `B`) shows the agenda as an airport departures board:
one row per command in the order they run, each `@tssent` once however
many copies the agenda sends, with what the satellite is over at the
time and a countdown. What has run sits above the line for now. The 3D
view labels the same commands on the track, with the same tooltip.

It is C99 compiled to WebAssembly with raylib for drawing and Clay for
layout. The plan model, checks, agenda, approval picture and orbit code
are the same files `mission_planner` and `simple_sat_ops` build
(`src/plan`, `src/proto`, `src/orbit`, `sgp4sdp4`), so the web planner
and the terminal one agree. Everything runs in the page; the only thing
it fetches is `tle/latest.tle`.

## Run it on this machine

```bash
web/planner/build.sh    # needs emcc and raylib's source (RAYLIB_SRC, default ~/src/raylib/src)
web/planner/serve.sh    # then open http://localhost:8080
```

`build.sh` puts the newest FrontierSat set from `~/FrontierSat/TLEs/` in
`dist/tle/latest.tle`; `TLE_FILE=<file>` picks another.

## The files

Save agenda downloads `YYYY-MM-DD-THHMML_agenda.txt`, the file
`simple_sat_ops` sends. The plan is kept in it, as `#:` comment lines at
the top, so there is no separate plan file: Open (or dropping the agenda
on the page) reads the plan back, in this page or in `mission_planner`.
While the checks report an error, the commands are held: written behind
`#! `, so none can be sent.

Team CSV downloads the same plan as the team's sheet. To add it to the
team's Google Sheet as a new tab: File, Import, Upload, then "Insert new
sheet(s)", with "Convert text to numbers, dates, and formulas" unticked.
There is no sheet while the commands are held.

## Publishing

`pages.yml` is a draft workflow that builds the page, fetches the day's
TLE from CelesTrak and deploys both to GitHub Pages, once a day and on
each change.
