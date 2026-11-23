#!/usr/bin/env python3
"""Merge raw cooler logs into clean CSVs, summary.json, and a standalone report.html.

    python tools/build_report.py run_logs/<run>/raw

Uses only the Python standard library.
"""
import argparse
import csv
import datetime as dt
import html
import json
import re
import statistics as st
from pathlib import Path

GAP_S = 90  # no sample for longer than this counts as a logging gap
MAX_CHART_POINTS = 1400
NUM_FIELDS = ("temp_c", "press_hpa", "lid_angle_deg", "accel_g", "temp_low_c", "temp_high_c", "rssi")
INT_FIELDS = ("boot", "uptime_s", "epoch", "lid_open", "wifi", "mqtt", "pub_ok", "pub_fail",
              "reconnects", "free_heap", "min_heap", "bmp_err", "mpu_err")


def num(value):
    try:
        return float(value) if value not in ("", None) else None
    except ValueError:
        return None


def read_rows(paths, stats):
    rows = []
    for path in paths:
        with path.open(newline="", encoding="utf-8", errors="replace") as handle:
            reader = csv.reader(handle)
            header = next(reader, None)
            if not header:
                continue
            for raw in reader:
                if len(raw) != len(header):  # usually a row cut off by power loss
                    stats["malformed_rows"] += 1
                    continue
                rows.append(dict(zip(header, raw)))
    return rows


def parse_samples(rows, stats):
    parsed = []
    for row in rows:
        try:
            for key in INT_FIELDS:
                row[key] = int(row[key])
            for key in NUM_FIELDS:
                row[key] = num(row[key])
        except (KeyError, ValueError):
            stats["malformed_rows"] += 1
            continue
        parsed.append(row)
    return parsed


def parse_events(rows, stats):
    parsed = []
    for row in rows:
        try:
            row["boot"], row["uptime_s"], row["epoch"] = int(row["boot"]), int(row["uptime_s"]), int(row["epoch"])
        except (KeyError, ValueError):
            stats["malformed_rows"] += 1
            continue
        row["temp_c"], row["lid_angle_deg"] = num(row.get("temp_c")), num(row.get("lid_angle_deg"))
        row["fields"] = dict(re.findall(r"(\w+)=(\S+)", row.get("detail", "")))
        parsed.append(row)
    return parsed


def boot_clocks(samples, events):
    """Map each boot's uptime to UTC. Boots with no NTP time are placed next to their neighbors."""
    info = {}
    for row in samples + events:
        item = info.setdefault(row["boot"], {"offsets": [], "first": row["uptime_s"], "last": row["uptime_s"]})
        item["first"] = min(item["first"], row["uptime_s"])
        item["last"] = max(item["last"], row["uptime_s"])
        if row["epoch"]:
            item["offsets"].append(row["epoch"] - row["uptime_s"])
    boots = sorted(info)
    for boot in boots:
        offsets = info[boot]["offsets"]
        info[boot]["offset"] = int(st.median(offsets)) if offsets else None
        info[boot]["estimated"] = not offsets
    known = [b for b in boots if info[b]["offset"] is not None]
    if not known:
        cursor = 0
        for boot in boots:
            info[boot]["offset"] = cursor - info[boot]["first"]
            cursor += info[boot]["last"] - info[boot]["first"] + 1
        return info, False
    first = boots.index(known[0])
    for i in range(first - 1, -1, -1):
        cur, nxt = info[boots[i]], info[boots[i + 1]]
        cur["offset"] = nxt["offset"] + nxt["first"] - 1 - cur["last"]
    for i in range(first + 1, len(boots)):
        cur, prev = info[boots[i]], info[boots[i - 1]]
        if cur["offset"] is None:
            cur["offset"] = prev["offset"] + prev["last"] + 1 - cur["first"]
    return info, True


def iso(ts, has_clock):
    if not has_clock:
        return ""
    return dt.datetime.fromtimestamp(ts, dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def fmt_duration(seconds):
    seconds = int(round(seconds))
    hours, rem = divmod(seconds, 3600)
    minutes, secs = divmod(rem, 60)
    if hours:
        return f"{hours}h {minutes:02d}m"
    if minutes:
        return f"{minutes}m {secs:02d}s"
    return f"{secs}s"


def lid_sessions(events, clocks, t0):
    sessions, current = [], None
    for ev in events:
        if ev["event"] == "BOOT" and current:
            current.update(end=None, note="device restarted while open")
            sessions.append(current)
            current = None
        elif ev["event"] == "LID_OPEN":
            current = {"start": ev["t"], "temp_start": ev["temp_c"], "end": None, "note": ev["fields"].get("source", "")}
        elif ev["event"] == "LID_CLOSE" and current:
            current.update(end=ev["t"], temp_end=ev["temp_c"], open_s=num(ev["fields"].get("open_s")))
            sessions.append(current)
            current = None
    if current:
        current["note"] = "still open at end of log"
        sessions.append(current)
    for item in sessions:
        item["start_h"] = (item["start"] - t0) / 3600
        item["end_h"] = (item["end"] - t0) / 3600 if item["end"] is not None else None
    return sessions


def summarize(samples, events, sessions, clocks, has_clock, stats):
    times = [s["t"] for s in samples]
    duration = times[-1] - times[0] if len(times) > 1 else 0
    gaps, weights = [], []
    for i, row in enumerate(samples):
        if i + 1 == len(samples):
            weights.append(0)
            break
        delta = samples[i + 1]["t"] - row["t"]
        weights.append(min(delta, GAP_S))
        if delta > GAP_S:
            gaps.append({"start": row["t"], "end": samples[i + 1]["t"], "seconds": delta,
                         "across_reboot": row["boot"] != samples[i + 1]["boot"]})
    covered = sum(weights)

    def share(test):
        return 100 * sum(w for r, w in zip(samples, weights) if test(r)) / covered if covered else 0

    temps = [s["temp_c"] for s in samples if s["temp_c"] is not None]
    temp_weighted = [(s["temp_c"], w) for s, w in zip(samples, weights) if s["temp_c"] is not None and w]
    weight_sum = sum(w for _, w in temp_weighted)
    boots = sorted(clocks)
    reboots = [e for e in events if e["event"] == "BOOT"][1:]
    reasons = {}
    for ev in reboots:
        reason = ev["fields"].get("reset", "unknown")
        reasons[reason] = reasons.get(reason, 0) + 1
    per_boot_max = lambda key: sum(max(s[key] for s in samples if s["boot"] == b)
                                   for b in boots if any(s["boot"] == b for s in samples))
    closed = [s for s in sessions if s.get("open_s") is not None]
    durations = [s["open_s"] for s in closed]
    rssi = [s["rssi"] for s in samples if s["rssi"] is not None]
    return {
        "has_wall_clock": has_clock,
        "estimated_boots": [b for b in boots if clocks[b]["estimated"]] if has_clock else boots,
        "start_utc": iso(times[0], has_clock),
        "end_utc": iso(times[-1], has_clock),
        "duration_s": duration,
        "duration_h": round(duration / 3600, 2),
        "samples": len(samples),
        "events": len(events),
        "malformed_rows_skipped": stats["malformed_rows"],
        "logging_coverage_pct": round(100 * covered / duration, 2) if duration else 0,
        "gaps": len(gaps),
        "longest_gap_s": max((g["seconds"] for g in gaps), default=0),
        "reboots": len(reboots),
        "reboot_reasons": reasons,
        "temp_min_c": round(min(temps), 2) if temps else None,
        "temp_max_c": round(max(temps), 2) if temps else None,
        "temp_mean_c": round(sum(t * w for t, w in temp_weighted) / weight_sum, 2) if weight_sum else None,
        "time_in_range_pct": round(share(lambda r: r["alert"] == "ok" and r["temp_c"] is not None), 2),
        "time_too_warm_pct": round(share(lambda r: r["alert"] == "too_warm"), 2),
        "time_too_cold_pct": round(share(lambda r: r["alert"] == "too_cold"), 2),
        "temp_alerts": sum(1 for e in events if e["event"] == "TEMP_ALERT" and e["fields"].get("to") != "ok"),
        "lid_openings": len(sessions),
        "lid_total_open_s": round(sum(durations), 1),
        "lid_median_open_s": round(st.median(durations), 1) if durations else 0,
        "lid_longest_open_s": round(max(durations), 1) if durations else 0,
        "wifi_uptime_pct": round(share(lambda r: r["wifi"] == 1), 2),
        "mqtt_uptime_pct": round(share(lambda r: r["mqtt"] == 1), 2),
        "mqtt_disconnects": sum(1 for e in events if e["event"] == "MQTT_DOWN"),
        "rssi_median_dbm": st.median(rssi) if rssi else None,
        "messages_published": per_boot_max("pub_ok"),
        "publish_failures": per_boot_max("pub_fail"),
        "min_free_heap_bytes": min(s["min_heap"] for s in samples),
        "bmp280_read_errors": per_boot_max("bmp_err"),
        "mpu6050_read_errors": per_boot_max("mpu_err"),
    }, gaps


def downsample(samples):
    if len(samples) <= MAX_CHART_POINTS:
        return samples
    buckets = MAX_CHART_POINTS // 2
    start, span = samples[0]["t"], max(samples[-1]["t"] - samples[0]["t"], 1)
    grouped = {}
    for row in samples:
        grouped.setdefault(min(int((row["t"] - start) / span * buckets), buckets - 1), []).append(row)
    kept = []
    for key in sorted(grouped):
        rows = grouped[key]
        valid = [r for r in rows if r["temp_c"] is not None]
        picks = {id(rows[0]): rows[0]}
        if valid:  # keep each bucket's extremes so short spikes stay visible
            low, high = min(valid, key=lambda r: r["temp_c"]), max(valid, key=lambda r: r["temp_c"])
            picks[id(low)], picks[id(high)] = low, high
        kept.extend(sorted(picks.values(), key=lambda r: r["t"]))
    return kept


def write_csv(path, fields, rows):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def build(raw_dir, out_dir=None):
    raw_dir, out_dir = Path(raw_dir), Path(out_dir) if out_dir else Path(raw_dir).parent
    out_dir.mkdir(parents=True, exist_ok=True)
    stats = {"malformed_rows": 0}
    samples = parse_samples(read_rows(sorted(raw_dir.glob("s*.csv")), stats), stats)
    events = parse_events(read_rows(sorted(raw_dir.glob("e*.csv")), stats), stats)
    if not samples:
        raise SystemExit(f"No sample rows found in {raw_dir}")
    clocks, has_clock = boot_clocks(samples, events)
    for row in samples + events:
        row["t"] = row["uptime_s"] + clocks[row["boot"]]["offset"]
        row["time_utc"] = iso(row["t"], has_clock)
        row["time_estimated"] = int(clocks[row["boot"]]["estimated"])
    samples.sort(key=lambda r: (r["t"], r["boot"], r["uptime_s"]))
    events.sort(key=lambda r: (r["boot"], r["uptime_s"]))
    t0 = min(r["t"] for r in samples + events)
    for row in samples + events:
        row["elapsed_h"] = round((row["t"] - t0) / 3600, 4)

    sessions = lid_sessions(events, clocks, t0)
    summary, gaps = summarize(samples, events, sessions, clocks, has_clock, stats)

    sample_fields = ["time_utc", "elapsed_h", "time_estimated", "boot", "uptime_s", "temp_c", "press_hpa",
                     "lid_open", "lid_angle_deg", "accel_g", "alert", "temp_low_c", "temp_high_c", "wifi",
                     "rssi", "mqtt", "pub_ok", "pub_fail", "reconnects", "free_heap", "min_heap",
                     "bmp_err", "mpu_err"]
    write_csv(out_dir / "samples.csv", sample_fields, samples)
    write_csv(out_dir / "events.csv", ["time_utc", "elapsed_h", "time_estimated", "boot", "uptime_s",
                                       "event", "temp_c", "lid_angle_deg", "detail"], events)
    session_rows = [{"start_elapsed_h": round(s["start_h"], 4),
                     "end_elapsed_h": "" if s["end_h"] is None else round(s["end_h"], 4),
                     "start_utc": iso(s["start"], has_clock),
                     "open_s": s.get("open_s", ""), "temp_start_c": s.get("temp_start"),
                     "temp_end_c": s.get("temp_end", ""), "note": s.get("note", "")} for s in sessions]
    write_csv(out_dir / "lid_sessions.csv", ["start_elapsed_h", "end_elapsed_h", "start_utc", "open_s",
                                             "temp_start_c", "temp_end_c", "note"], session_rows)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    chart = downsample(samples)
    payload = {
        "t0": t0, "hasClock": has_clock,
        "t": [round((r["t"] - t0) / 3600, 4) for r in chart],
        "temp": [r["temp_c"] for r in chart], "low": [r["temp_low_c"] for r in chart],
        "high": [r["temp_high_c"] for r in chart], "lid": [r["lid_open"] for r in chart],
        "wifi": [r["wifi"] for r in chart], "mqtt": [r["mqtt"] for r in chart],
        "rssi": [r["rssi"] for r in chart], "heap": [round(r["free_heap"] / 1024, 1) for r in chart],
        "gaps": [[(g["start"] - t0) / 3600, (g["end"] - t0) / 3600] for g in gaps],
        "lid_bands": [[s["start_h"], s["end_h"] if s["end_h"] is not None else s["start_h"]] for s in sessions],
        "reboots": [(e["t"] - t0) / 3600 for e in events if e["event"] == "BOOT"][1:],
    }
    report = out_dir / "report.html"
    report.write_text(render(summary, payload, events, session_rows), encoding="utf-8")
    return report


NOTABLE = {"BOOT", "TEMP_ALERT", "SENSOR_LOST", "SENSOR_OK", "CALIBRATE_FAIL", "LOG_FULL", "THRESHOLDS", "OFFLINE_MODE"}


def table(headers, rows):
    head = "".join(f"<th>{html.escape(h)}</th>" for h in headers)
    body = "".join("<tr>" + "".join(f"<td>{html.escape(str(c))}</td>" for c in row) + "</tr>" for row in rows)
    return f'<div class="scroll"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def render(s, payload, events, sessions):
    value = lambda v, unit="": "n/a" if v is None else f"{v}{unit}"
    tiles = [
        ("Run length", fmt_duration(s["duration_s"]), f'{s["logging_coverage_pct"]}% logged, {s["gaps"]} gap{"" if s["gaps"] == 1 else "s"}'),
        ("Time in safe range", f'{s["time_in_range_pct"]}%', f'{s["time_too_warm_pct"]}% too warm, {s["time_too_cold_pct"]}% too cold'),
        ("Temperature", value(s["temp_mean_c"], " °C"), f'mean; {value(s["temp_min_c"])} to {value(s["temp_max_c"])} °C'),
        ("Lid openings", str(s["lid_openings"]), f'{fmt_duration(s["lid_total_open_s"])} open in total'),
        ("Longest opening", fmt_duration(s["lid_longest_open_s"]), f'median {fmt_duration(s["lid_median_open_s"])}'),
        ("Reboots", str(s["reboots"]), ", ".join(f"{k}: {v}" for k, v in s["reboot_reasons"].items()) or "none"),
        ("MQTT connected", f'{s["mqtt_uptime_pct"]}%', f'{s["mqtt_disconnects"]} disconnect{"" if s["mqtt_disconnects"] == 1 else "s"}'),
        ("Lowest free memory", f'{s["min_free_heap_bytes"] / 1024:.0f} KB', f'{s["bmp280_read_errors"] + s["mpu6050_read_errors"]} sensor read errors'),
    ]
    tile_html = "".join(f'<div class="tile"><div class="label">{html.escape(a)}</div><div class="big">{html.escape(b)}</div>'
                        f'<div class="sub">{html.escape(c)}</div></div>' for a, b, c in tiles)
    when = f'{s["start_utc"]} to {s["end_utc"]}' if s["has_wall_clock"] else "No network time was available, so the time axis shows elapsed hours"
    warning = ""
    if s["has_wall_clock"] and s["estimated_boots"]:
        warning = f'<p class="note">Boots {html.escape(str(s["estimated_boots"]))} never got network time, so their position on the timeline is estimated.</p>'
    notable = [(f'{e["elapsed_h"]:.2f}', e["time_utc"], e["event"], value(e["temp_c"]), e.get("detail", ""))
               for e in events if e["event"] in NOTABLE]
    lid_rows = [(f'{r["start_elapsed_h"]:.2f}', r["start_utc"], fmt_duration(r["open_s"]) if r["open_s"] != "" else "n/a",
                 value(r["temp_start_c"]), value(r["temp_end_c"] if r["temp_end_c"] != "" else None), r["note"]) for r in sessions]
    data = json.dumps(payload, separators=(",", ":")).replace("</", "<\\/")
    return (PAGE.replace("__TILES__", tile_html).replace("__WHEN__", html.escape(when)).replace("__WARNING__", warning)
            .replace("__EVENTS__", table(["Hour", "UTC", "Event", "°C", "Detail"], notable))
            .replace("__LID__", table(["Hour", "UTC", "Open for", "Start °C", "End °C", "Note"], lid_rows))
            .replace("__DATA__", data))


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Cooler Run Report</title>
<style>
:root{color-scheme:light;--bg:#f6f6f4;--surface:#fcfcfb;--ink:#0b0b0b;--ink2:#52514e;--muted:#74736e;--grid:#e6e5e0;--line:#d6d5cf;--series:#2a78d6;--band:#8a897f33;--bad:#e34948}
@media (prefers-color-scheme:dark){:root:where(:not([data-theme="light"])){color-scheme:dark;--bg:#111110;--surface:#1a1a19;--ink:#f0efec;--ink2:#c3c2b7;--muted:#99988e;--grid:#2c2c2a;--line:#3a3a37;--series:#3987e5;--band:#c3c2b72e;--bad:#e66767}}
:root[data-theme="dark"]{color-scheme:dark;--bg:#111110;--surface:#1a1a19;--ink:#f0efec;--ink2:#c3c2b7;--muted:#99988e;--grid:#2c2c2a;--line:#3a3a37;--series:#3987e5;--band:#c3c2b72e;--bad:#e66767}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
main{max-width:1120px;margin:auto;padding:32px 16px 56px}h1{font-size:28px;margin:0 0 4px}h2{font-size:17px;margin:0 0 2px}.when,.note,.cap{color:var(--ink2)}.when{margin:0 0 22px}.cap{font-size:13px;margin:0 0 10px}
.tiles{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:10px;margin-bottom:14px}.tile,.card{background:var(--surface);border:1px solid var(--line);border-radius:10px}.tile{padding:13px 14px}.label{font-size:12.5px;color:var(--ink2)}.big{font-size:24px;font-weight:650;font-variant-numeric:tabular-nums;margin:2px 0}.sub{font-size:12.5px;color:var(--muted)}
.card{padding:16px;margin-top:12px;position:relative}.plot{width:100%;display:block;touch-action:pan-y}svg text{fill:var(--muted);font-size:11px}.key{display:flex;flex-wrap:wrap;gap:14px;font-size:12.5px;color:var(--ink2);margin-bottom:6px}.sw{display:inline-block;width:14px;height:10px;border-radius:2px;margin-right:5px}
#tip{position:fixed;display:none;pointer-events:none;background:var(--surface);color:var(--ink);border:1px solid var(--line);border-radius:8px;padding:8px 10px;font-size:12.5px;box-shadow:0 4px 16px #0003;z-index:5;white-space:nowrap}
.scroll{overflow:auto;max-height:360px}table{border-collapse:collapse;width:100%;font-size:13px}th{position:sticky;top:0;background:var(--surface);text-align:left;color:var(--ink2);font-weight:600}th,td{padding:6px 10px 6px 0;border-bottom:1px solid var(--grid);white-space:nowrap}
@media(max-width:760px){.tiles{grid-template-columns:repeat(2,minmax(0,1fr))}.big{font-size:20px}}
</style></head><body><main>
<h1>Cooler Run Report</h1><p class="when">__WHEN__</p>__WARNING__<section class="tiles">__TILES__</section>
<section class="card"><h2>Cooler temperature</h2><p class="cap">Dashed lines are the safe limits. Shaded bands are lid openings, and vertical red lines are reboots.</p><div class="key"><span><i class="sw" style="background:var(--series)"></i>Temperature</span><span><i class="sw" style="background:var(--band)"></i>Lid open</span><span><i class="sw" style="background:var(--bad)"></i>Reboot</span></div><div id="temp"></div></section>
<section class="card"><h2>Connectivity</h2><p class="cap">Filled means connected. Blank stretches mean disconnected or not logging.</p><div id="links"></div></section>
<section class="card"><h2>Wi-Fi signal (dBm)</h2><p class="cap">Closer to zero is stronger.</p><div id="rssi"></div></section>
<section class="card"><h2>Free memory (KB)</h2><p class="cap">A steady downward slope would indicate a memory leak.</p><div id="heap"></div></section>
<section class="card"><h2>Lid openings</h2><p class="cap">Hour is measured from the start of the run.</p>__LID__</section>
<section class="card"><h2>Alerts, reboots and faults</h2><p class="cap">The complete record is in events.csv.</p>__EVENTS__</section>
</main><div id="tip"></div><script>
const D=__DATA__,NS="http://www.w3.org/2000/svg",tip=document.getElementById("tip"),maxT=Math.max(D.t[D.t.length-1],.001);
const el=(n,a,p)=>{const e=document.createElementNS(NS,n);for(const k in a)e.setAttribute(k,a[k]);p&&p.appendChild(e);return e};
const nice=(a,b,n)=>{const r=(b-a)||1,s=r/n,m=10**Math.floor(Math.log10(s)),u=[1,2,5,10].find(x=>x*m>=s)*m,o=[];for(let v=Math.ceil(a/u)*u;v<=b+u*.001;v+=u)o.push(+v.toFixed(6));return o};
const clock=h=>D.hasClock?new Date((D.t0+h*3600)*1000).toLocaleString([], {month:"short",day:"numeric",hour:"numeric",minute:"2-digit"}):`${h.toFixed(2)} h`;
const near=h=>{let a=0,b=D.t.length-1;while(b-a>1){const m=(a+b)>>1;D.t[m]<h?a=m:b=m}return Math.abs(D.t[a]-h)<Math.abs(D.t[b]-h)?a:b};
const inGap=(a,b)=>D.gaps.some(g=>g[0]>=a-1e-6&&g[1]<=b+1e-6);
function frame(host,h,vals,opt={}){host.textContent="";const w=Math.max(host.clientWidth,300),m={l:44,r:12,t:8,b:24},svg=el("svg",{class:"plot",viewBox:`0 0 ${w} ${h}`,height:h,role:"img","aria-label":opt.label||"chart"},host);
let lo=Math.min(...vals),hi=Math.max(...vals);if(!isFinite(lo)){lo=0;hi=1}const pad=((hi-lo)||1)*.08;lo-=pad;hi+=pad;const x=v=>m.l+v/maxT*(w-m.l-m.r),y=v=>h-m.b-(v-lo)/(hi-lo)*(h-m.t-m.b);
for(const v of nice(lo,hi,4)){el("line",{x1:m.l,x2:w-m.r,y1:y(v),y2:y(v),stroke:"var(--grid)"},svg);const t=el("text",{x:m.l-7,y:y(v)+4,"text-anchor":"end"},svg);t.textContent=v}
for(const v of nice(0,maxT,w<560?4:8)){const t=el("text",{x:x(v),y:h-7,"text-anchor":"middle"},svg);t.textContent=`${v}h`}return{svg,x,y,m,w,h}}
function path(f,key){let d="",on=false;for(let i=0;i<D.t.length;i++){const v=D[key][i];if(v==null){on=false;continue}if(on&&inGap(D.t[i-1],D.t[i]))on=false;d+=`${on?"L":"M"}${f.x(D.t[i]).toFixed(1)} ${f.y(v).toFixed(1)}`;on=true}return d}
function hover(f,fmt){const c=el("line",{y1:f.m.t,y2:f.h-f.m.b,stroke:"var(--muted)",visibility:"hidden"},f.svg),r=el("rect",{x:f.m.l,y:0,width:f.w-f.m.l-f.m.r,height:f.h,fill:"transparent"},f.svg);
r.addEventListener("pointermove",e=>{const b=f.svg.getBoundingClientRect(),h=(e.clientX-b.left)*(f.w/b.width-0);const i=near((h-f.m.l)/(f.w-f.m.l-f.m.r)*maxT),X=f.x(D.t[i]);c.setAttribute("x1",X);c.setAttribute("x2",X);c.setAttribute("visibility","visible");tip.innerHTML=fmt(i);tip.style.display="block";tip.style.left=Math.min(e.clientX+14,innerWidth-tip.offsetWidth-8)+"px";tip.style.top=Math.max(e.clientY-tip.offsetHeight-10,6)+"px"});
r.addEventListener("pointerleave",()=>{c.setAttribute("visibility","hidden");tip.style.display="none"})}
const info=i=>`<b>${clock(D.t[i])}</b><br>Temp: ${D.temp[i]??"n/a"} °C<br>Lid: ${D.lid[i]?"open":"closed"}<br>Wi-Fi: ${D.wifi[i]?D.rssi[i]+" dBm":"down"} · MQTT: ${D.mqtt[i]?"up":"down"}<br>Free memory: ${D.heap[i]} KB`;
function lineChart(id,key,h,label,extra){const vals=D[key].filter(v=>v!=null).concat(extra?D.low.concat(D.high).filter(v=>v!=null):[]),f=frame(document.getElementById(id),h,vals,{label});
if(extra){for(const b of D.lid_bands)el("rect",{x:f.x(b[0]),y:f.m.t,width:Math.max(f.x(b[1])-f.x(b[0]),1.5),height:f.h-f.m.t-f.m.b,fill:"var(--band)"},f.svg);for(const k of ["low","high"])el("path",{d:path(f,k),fill:"none",stroke:"var(--muted)","stroke-width":1.2,"stroke-dasharray":"5 4"},f.svg);for(const r of D.reboots)el("line",{x1:f.x(r),x2:f.x(r),y1:f.m.t,y2:f.h-f.m.b,stroke:"var(--bad)","stroke-width":1.5},f.svg);
const last=D.t.length-1;for(const [k,n] of [["high","High limit"],["low","Low limit"]]){if(D[k][last]==null)continue;const t=el("text",{x:f.w-f.m.r-4,y:f.y(D[k][last])-5,"text-anchor":"end"},f.svg);t.textContent=`${n} ${D[k][last]} °C`}}
el("path",{d:path(f,key),fill:"none",stroke:"var(--series)","stroke-width":2,"stroke-linejoin":"round"},f.svg);hover(f,info)}
function strips(){const host=document.getElementById("links");host.textContent="";const w=Math.max(host.clientWidth,300),h=86,m={l:58,r:12},svg=el("svg",{class:"plot",viewBox:`0 0 ${w} ${h}`,height:h,role:"img","aria-label":"Wi-Fi and MQTT connection timeline"},host),x=v=>m.l+v/maxT*(w-m.l-m.r);
[["wifi","Wi-Fi",8],["mqtt","MQTT",36]].forEach(([k,n,y])=>{const t=el("text",{x:0,y:y+14},svg);t.textContent=n;el("rect",{x:m.l,y,width:w-m.l-m.r,height:20,fill:"var(--grid)",rx:3},svg);for(let i=0;i<D.t.length-1;i++){if(!D[k][i]||inGap(D.t[i],D.t[i+1]))continue;el("rect",{x:x(D.t[i]),y,width:Math.max(x(D.t[i+1])-x(D.t[i])+.4,.8),height:20,fill:"var(--series)"},svg)}});
for(const v of nice(0,maxT,w<560?4:8)){const t=el("text",{x:x(v),y:h-6,"text-anchor":"middle"},svg);t.textContent=`${v}h`}}
function draw(){lineChart("temp","temp",340,"Cooler temperature over time",true);strips();lineChart("rssi","rssi",150,"Wi-Fi signal over time");lineChart("heap","heap",150,"Free memory over time")}
draw();let rt;addEventListener("resize",()=>{clearTimeout(rt);rt=setTimeout(draw,120)});
</script></body></html>"""


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("raw_dir", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    print(f"Report: {build(args.raw_dir, args.out)}")
