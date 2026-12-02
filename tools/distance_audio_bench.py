"""Real-recording playback at fixed distance, decreasing playback amplitude.

Does not change Windows master volume or calibration. Reports diagnostics,
not absolute accuracy: user-provided 180..270 degrees is only a broad sector.
Cached source URLs/attribution remain in the original real-audio manifests.
"""
import argparse
import json
import math
from pathlib import Path
import re
import statistics
import time
import winsound
import serial
from real_audio_bench import playback_file

ROOT = Path(__file__).resolve().parents[1]


def summary(rows):
    valid = [r for r in rows if r.get('status') == 'valid']
    def number(row, key):
        return float(re.match(r'[-\d.]+', row[key])[0])
    angles = [number(r, 'DOA') for r in valid]
    raw = [number(r, 'raw') for r in rows]
    def circular(values):
        if not values:
            return None
        x = statistics.mean(math.cos(math.radians(a)) for a in values)
        y = statistics.mean(math.sin(math.radians(a)) for a in values)
        mean = math.degrees(math.atan2(y, x)) % 360
        error = sorted(abs((a - mean + 180) % 360 - 180) for a in values)
        return dict(mean=round(mean, 1), spread90=round(error[int((len(error)-1)*.9)], 1),
                    in_expected_sector=round(sum(180 <= a <= 270 for a in values)/len(values), 3))
    return dict(rows=len(rows), accepted_rows=len(valid),
                accepted_fraction=round(len(valid)/max(1, len(rows)), 3),
                direction=circular(angles), raw_direction=circular(raw),
                band_rms_median=round(statistics.median(number(r, 'br') for r in rows), 6) if rows else None,
                floor_median=round(statistics.median(number(r, 'fl') for r in rows), 6) if rows else None,
                score_median=round(statistics.median(number(r, 'srp') for r in rows), 4) if rows else None,
                confidence_median=round(statistics.median(number(r, 'conf') for r in rows), 4) if rows else None,
                processing_us_median=round(statistics.median(number(r, 'us') for r in rows)) if rows else None,
                clipping_rows=sum(int(r['oc']) > 0 for r in rows),
                overflows_range=[min(int(r['ovf']) for r in rows), max(int(r['ovf']) for r in rows)] if rows else None)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--port', default='COM23')
    ap.add_argument('--out', required=True, type=Path)
    ap.add_argument('--levels', default='0,-6,-12,-18')
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--names', default='speech-Garth_Comira,engine-2-106014-A-44.wav')
    ap.add_argument('--channel', choices=['left','right','both'], default='left')
    args = ap.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    items = []
    for manifest in ['.fetch/real-audio/manifest.json', '.fetch/extended-audio/manifest.json']:
        items.extend(json.loads((ROOT/manifest).read_text(encoding='utf-8')))
    names = args.names.split(',')
    selected = [next(i for i in items if i['name'] == name) for name in names]
    levels = [float(x) for x in args.levels.split(',')]
    prepared = {(i['name'], db): playback_file(i, 2 * 10**(db/20), args.channel)
                for i in selected for db in levels}
    results = []
    ser = serial.Serial(port=None, baudrate=115200, timeout=.02)
    ser.dtr = ser.rts = False
    ser.port = args.port
    ser.open()
    pending = b''
    offset = None
    epoch = time.monotonic()
    with args.out.with_suffix('.log').open('w', encoding='utf-8') as log:
        def capture(seconds, start=None, duration=0):
            nonlocal pending, offset
            rows = []
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                pending += ser.read(ser.in_waiting or 1)
                while b'\n' in pending:
                    raw_line, pending = pending.split(b'\n', 1)
                    line = raw_line.decode('utf-8', 'replace').strip()
                    match = re.search(r'frame_ms=(\d+)', line)
                    recv = time.monotonic()
                    if not match: continue
                    device = int(match[1]) / 1000
                    offset = min(offset, recv-device) if offset is not None else recv-device
                    frame = device + offset
                    log.write(f'[{frame-epoch:.4f}] recv={recv-epoch:.4f} {line}\n')
                    if start is None or start+.35 <= frame <= start+duration-.1:
                        fields = dict(re.findall(r'(\w+)=([^\s]+)', line))
                        if 'status' in fields: rows.append(fields)
            log.flush()
            return rows
        try:
            capture(3)
            quiet = summary(capture(3))
            print('QUIET', json.dumps(quiet), flush=True)
            for run in range(args.repeat):
                for db in levels:
                    for item in selected:
                        path, duration = prepared[(item['name'], db)]
                        start = time.monotonic()
                        log.write('CLIP '+json.dumps(dict(name=item['name'],db=db,start=start-epoch,duration=duration))+'\n')
                        winsound.PlaySound(str(path), winsound.SND_FILENAME | winsound.SND_ASYNC)
                        rows = capture(duration+1, start, duration)
                        record = dict(name=item['name'],db=db,run=run,**summary(rows))
                        results.append(record)
                        print(json.dumps(record),flush=True)
                        args.out.write_text(json.dumps(dict(quiet=quiet,results=results),indent=2),encoding='utf-8')
                        gap=summary(capture(1.5))
                        record['following_gap']=gap
                        args.out.write_text(json.dumps(dict(quiet=quiet,results=results),indent=2),encoding='utf-8')
        finally:
            winsound.PlaySound(None,0)
            ser.close()


if __name__ == '__main__': main()
