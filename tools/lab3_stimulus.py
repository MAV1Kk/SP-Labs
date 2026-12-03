"""Drive a running SealSlope board over RFC 2217 or a serial device."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import time

import serial


def utc():
    return datetime.now(timezone.utc).isoformat()


def save(path, obj):
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(obj, indent=2, ensure_ascii=False) + '\n')
    temporary.replace(path)


def collect(connection, args, out, max_host, running, key):
    timings = []
    first = last = None
    last_change = time.monotonic()
    first_live_wall = None
    boot = 0
    close_from = None
    result_count = 0
    dump_end = None
    deadline_ms = None
    faults = []
    next_trial = 3000
    pending_status = None
    observed_store = 0
    flood_points = [(140, 2), (155, 10), (171, 30), (186, 60), (201, 100), (217, 200)]
    next_send = None
    stage = None
    recovered_dump = False
    pages_requested = False
    pages_done = False
    dump_repeat = None
    incomplete = bytearray()
    with (out/'uart.raw').open('wb', buffering=0) as raw, (out/'commands.jsonl').open('w', buffering=1) as commands:
        def transmit(packets, label):
            connection.write(packets)
            commands.write(json.dumps({'mcu_live_ms':last,'host':utc(),'kind':label,'hex':packets.hex()})+'\n')

        while time.monotonic() < max_host and running():
            block = connection.read(256)
            if block:
                raw.write(block)
                incomplete.extend(block)
            completed = incomplete.rfind(b'\n')
            if completed < 0:
                lines = []
            else:
                lines = incomplete[:completed+1].splitlines()
                del incomplete[:completed+1]
            for value in lines:
                if value.startswith(b'BOOT'):
                    boot += 1
                if value.startswith(b'RESULT '):
                    result_count += 1
                if value.startswith(b'DUMP_END ') and close_from is not None and last is not None and last >= close_from - 1000:
                    dump_end = value.decode('ascii', errors='replace')
                if value.startswith(b'PAGE_END'):
                    pages_done = True
                if value.startswith(b'STORE ') and b' ok=1 ' in value:
                    observed_store += 1
                if value.startswith(b'ACK ') and b'cmd=DUMP ok=0' in value and close_from is not None and not recovered_dump:
                    recovered_dump = True
                    transmit(b'DUMP\n', 'retry-final-dump')
                match = re.match(rb'LIVE t=(\d+)', value)
                if not match:
                    continue
                release = re.search(rb' slot=(\d+)', value)
                time_ms = int(release[1] if release else match[1])
                delta = time_ms - last if last is not None else 1000
                acceptable = delta == 1000 if release else 960 <= delta <= 1040
                if not acceptable:
                    faults.append([last,time_ms])
                last = time_ms
                last_change = time.monotonic()
                if first is None:
                    first = last
                    first_live_wall = last_change
                    deadline_ms = first + args.seconds * 1000
                timings.append(last)
                if len(timings) == 3:
                    save(out/'first-three-live.json', {'mcu_ms':last,'boot':boot,'host':utc(),'elf_sha256':key})
                if first is not None and not (out/'first-3-minutes.json').exists() and last-first >= 180000:
                    save(out/'first-3-minutes.json', {'mcu_span_ms':last-first,'host_seconds':last_change-first_live_wall,'last_ms':last,'gaps':faults,'boot':boot,'results':result_count,'stored':observed_store,'at_utc':utc()})
                nominal = args.mode in ('probe','rehearsal','s2')
                time_to_close = deadline_ms - time_ms
                if close_from is None and nominal and time_to_close >= 15_000 and time_ms - first >= next_trial:
                    transmit(b'START\n','nominal-start')
                    next_trial += 90_000 if args.mode in ('s2', 'rehearsal') else 16_000
                    pending_status = time_ms + 4300
                if close_from is None and pending_status is not None and time_ms >= pending_status:
                    transmit(b'STATUS\n','observe-hold')
                    pending_status = None
                if args.mode == 's3' and close_from is None:
                    seconds = (last-first)//1000
                    if seconds in (5,8,23,38,51,60,77,84,89,92,99):
                        transmit(b'STATUS\n','boundary-status')
                    if seconds in (77, 103, 116, 131, 145, 174, 193, 208, 230):
                        transmit(b'DUMP\n','overlap-export')
                    if seconds == 78:
                        transmit(b'x'*64+b'\nWHAT\n','invalid-lines')
                    if seconds in (85,87,90,92,94):
                        transmit(b'START\n', 'fault-start')
                    if seconds >= 245 and seconds <= 324 and seconds % 2 == 1:
                        transmit(b'START\n', 'journal-rotation-start')
                    if seconds >= 246 and seconds <= 325 and seconds % 2 == 0:
                        transmit(b'CANCEL\n','journal-rotation-result')
                if close_from is None and last >= deadline_ms:
                    close_from = last
                    transmit((b'STATS\nSTATUS\nDUMP\n' if args.mode != 's1' else b'STATS\nSTATUS\n'), 'final-checks')
                    if args.diagnostics:
                        transmit(b'TASKS\n', 'rtos-stats')
            if time.monotonic() - last_change > 95:
                raise RuntimeError('MCU LIVE output stopped for 95 seconds')
            if args.mode == 's3' and first is not None and last is not None and close_from is None:
                second = (last-first)/1000
                if 99 <= second < 223:
                    host_now = time.monotonic()
                    if dump_repeat is None or host_now >= dump_repeat:
                        transmit(b'DUMP\n', 'storage-button-export')
                        dump_repeat = host_now + 0.46
                rate = next((rate for start,rate in flood_points if start <= second < start+8),None)
                if rate != stage:
                    stage = rate
                    next_send = time.monotonic()
                if rate and next_send is not None and time.monotonic() >= next_send:
                    count = min(max(1,int((time.monotonic()-next_send)*rate)+1), max(1,rate//8))
                    transmit(b'STATUS\n'*count, f'load-{rate}-per-second')
                    next_send += count/rate
            if close_from is not None and last is not None:
                if args.pages and not pages_requested and (dump_end or last-close_from >= 4_000):
                    transmit(b'PAGES\n','readback-physical-journal')
                    pages_requested = True
                if last-close_from >= 4_000:
                    if args.pages and (pages_done or last-close_from >= 22_000):
                        break
                    if not args.pages and (args.mode == 's1' or dump_end or last-close_from >= 10_000):
                        break
    valid = first is not None and last is not None and last-first >= args.seconds*1000 and boot == 1 and not faults
    return {'valid':valid,'elf_sha256':key,'mode':args.mode,'required_ms':args.seconds*1000,'first_ms':first,
            'last_ms':last,'elapsed_mcu_ms':last-first if first is not None else 0,'boot_count':boot,'gaps':faults,
            'live_count':len(timings),'results':result_count,'stored':observed_store,'dump_end':dump_end,'page_export':pages_done,'at_utc':utc()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('serial_url', help='For example rfc2217://127.0.0.1:48793')
    parser.add_argument('firmware_elf', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('s1', 's2', 's3', 'ramp', 'restart', 'rehearsal'), required=True)
    parser.add_argument('--seconds', type=int, required=True)
    parser.add_argument('--pages', action='store_true')
    parser.add_argument('--diagnostics', action='store_true', help='Request TASKS after the measured window')
    args = parser.parse_args()
    if args.seconds <= 0:
        parser.error('--seconds must be positive')
    key = hashlib.sha256(args.firmware_elf.read_bytes()).hexdigest()
    args.output.mkdir()
    save(args.output / 'plan.json', {'hashes': {'firmware.elf': key}})
    limit = time.monotonic() + 2.25 * args.seconds + 145
    with serial.serial_for_url(args.serial_url, 115200, timeout=0.12) as connection:
        result = collect(connection, args, args.output, limit, lambda: True, key)
    save(args.output / 'result.json', result)
    raise SystemExit(0 if result['valid'] else 1)


if __name__ == '__main__':
    main()
