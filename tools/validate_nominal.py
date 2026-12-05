"""Validate the measured MCU interval and its pressure, storage and UART records."""

from pathlib import Path
import argparse
import json
import re
import sys

from measure_lab3 import dist, flash_pages, parse_values


def validate(folder):
    result = json.loads((folder / 'result.json').read_text())
    lines = (folder / 'uart.raw').read_text(errors='replace').splitlines()
    by_type = {}
    for line in lines:
        name, _, _ = line.partition(' ')
        by_type.setdefault(name, []).append(parse_values(line))
    live = by_type.get('LIVE', [])
    begin = result.get('first_ms')
    duration = result['required_ms']
    window = [row for row in live if begin is not None and begin <= row.get('slot', -1) <= begin + duration]
    commands = [json.loads(row) for row in (folder/'commands.jsonl').read_text().splitlines()]
    starts = sum(row['kind'] == 'nominal-start' for row in commands)
    trial = by_type.get('RESULT', [])
    ids = [row.get('trial') for row in trial]
    stores = [row.get('id') for row in by_type.get('STORE', []) if row.get('ok') == 1]
    expected = list(range(1, starts + 1))
    entry_ids = [row.get('trial') for row in by_type.get('ENTRY', [])]
    dips = [row for row in window if row.get('e') or row.get('se')]
    end = window[-1] if window else {}
    load = by_type.get('LOAD', [])
    memory = by_type.get('MEM', [])
    stats = by_type.get('STAT', [])
    journal = flash_pages(lines,folder)
    check_pages = any(row['kind'] == 'readback-physical-journal' for row in commands)
    recorded_ids = [row['id'] for row in journal['crc_valid']]
    checks = {
        'one_boot_and_complete_contiguous_mcu_interval': result.get('valid') and len(window) == duration//1000 + 1,
        'expected_nominal_trials': starts == len(range(3000, duration-14999, 90_000)),
        'all_nominal_results_pass': ids == expected and all(row.get('result') == 'PASS' and row.get('valid', 0) >= 76 for row in trial),
        'all_results_committed_and_last_32_exported': expected == stores and entry_ids == expected[-32:],
        'journal_readback': not check_pages or (journal['seen_pages']==128 and recorded_ids==expected and not journal['torn']),
        'no_sensor_flash_or_uart_errors': not dips and bool(load) and not any(row.get('drop') or row.get('ore') for row in load),
        'stats_and_watermark_available': len(stats) >= 10 and bool(memory) and memory[-1].get('heap') == 0 and memory[-1].get('stack',1024) < 1024,
        'analyzer_capture_available': bool(result.get('native_vcd_sha256')),
    }
    body = {
        'valid': all(checks.values()), 'checks': checks, 'collector':result, 'nominal_trials':starts,
        'result_hold_samples': dist([row['valid'] for row in trial if 'valid' in row]),
        'adc_success_in_window': end.get('a',0) - (window[0].get('a',0) if window else 0),
        'bmp_success_in_window': end.get('b',0) - (window[0].get('b',0) if window else 0),
        'mcu_last_sample': end, 'load_at_last_slot': load[len(window)-1] if window and len(load) >= len(window) else {},
        'busy_us_in_window': dist([row['busy'] for row in load[:len(window)] if 'busy' in row]),
        'memory': memory, 'stats':stats, 'crc_valid': recorded_ids, 'exported_ids':entry_ids,
    }
    file = folder / 'S2.result.json'
    temp = file.with_suffix('.tmp')
    temp.write_text(json.dumps(body,indent=2)+'\n')
    temp.replace(file)
    print(json.dumps(body,indent=2))
    return body['valid']


if __name__ == '__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    sys.exit(0 if validate(parser.parse_args().output) else 1)
