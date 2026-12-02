import argparse
from bisect import bisect_right
from collections import Counter, defaultdict, deque
from pathlib import Path
from statistics import mean, median
import json
import re
import zlib


def parse_values(line):
    fields = {}
    for field, val in re.findall(r'(\w+)=([\w.-]+)', line):
        fields[field] = int(val) if re.fullmatch(r'-?\d+', val) else val
    return fields


def vcd_signals(path):
    channels = {}
    signals = {}
    now = 0
    with path.open() as capture:
        for row in capture:
            line = row.rstrip('\n')
            if line.startswith('$var'):
                _, _, _, key, name, _ = line.split()
                channels[key] = name
                signals[name] = []
            elif line.startswith('#'):
                now = int(line[1:])
            elif len(line) == 2 and line[0] in '01' and line[1] in channels:
                output = signals[channels[line[1]]]
                value=int(line[0])
                if not output or output[-1][1] != value:
                    output.append((now,value))
    return now, signals


def uart_lines(edges):
    if not edges:
        return []
    bit = 1e9 / 115200
    stamps = [t for t,_ in edges]
    def state(at):
        index = bisect_right(stamps, at)-1
        return edges[index][1] if index >= 0 else 1
    busy_until = 0
    buffer = bytearray()
    started = None
    lines = []
    for stamp, value in edges:
        if stamp < busy_until or value or stamp < 800000:
            continue
        if state(stamp + 0.5*bit) or not state(stamp + 9.5*bit):
            continue
        byte=sum(state(stamp+(i+1.5)*bit)<<i for i in range(8))
        busy_until=stamp+9.5*bit
        if started is None:
            started=stamp
        buffer.append(byte)
        if byte == 10:
            lines.append((started,int(stamp+10*bit),bytes(buffer).decode('ascii',errors='replace').rstrip('\r\n')))
            buffer.clear()
            started=None
    return lines


def dist(vals):
    if not vals:
        return {'n':0}
    sorted_vals=sorted(vals)
    return dict(n=len(vals),min=min(vals),avg=round(mean(vals),6),median=median(vals),
                p99=sorted_vals[min(len(vals)-1,(99*len(vals))//100)],max=max(vals))


def flash_pages(lines, out):
    segments={parse_values(line)['off']:b for line in lines if (b:=re.fullmatch(r'PAGE off=\d+ data=([0-9a-f]{64})',line))}
    valid=[]
    torn=[]
    if sorted(segments) == list(range(0,4096,32)):
        blob=b''.join(bytes.fromhex(segments[offset][1]) for offset in range(0,4096,32))
        (out/'journal.bin').write_bytes(blob)
        for offset in range(0,len(blob),32):
            c=blob[offset:offset+32]
            if c == b'\xff'*32:
                continue
            record_id=int.from_bytes(c[4:8],'little')
            if c[:4] == b'1PLS' and zlib.crc32(c[:28])==int.from_bytes(c[28:],'little'):
                valid.append({'slot':offset//32,'id':record_id,'result_byte':c[24],'reason_byte':c[25]})
            else:
                torn.append({'slot':offset//32,'id':record_id,'bytes':c.hex()})
    return {'seen_pages':len(segments),'crc_valid':valid,'torn':torn}


def edges_rise(signal, start=0, end=1e100):
    return [t for t,v in signal if v and start < t < end]


def differences(timestamps, divisor):
    return [(b-a)/divisor for a,b in zip(timestamps,timestamps[1:])]


def key_pairs(signals):
    physical=[t for t,v in signals.get('KEY',[]) if not v and t>1000000]
    accepted=[t for t,_ in signals.get('KEY_ACCEPT',[]) if t>1000000]
    stable=[]
    for t in physical:
        if stable and t-stable[-1] < 25000000:
            stable[-1]=t
        else:
            stable.append(t)
    pairs=[]
    j=0
    for t in accepted:
        while j+1<len(stable) and stable[j+1] <= t: j+=1
        if j<len(stable) and t>stable[j]:
            pairs.append({'start_ms':stable[j]/1e6,'reaction_ms':t/1e6,'lag_ms':(t-stable[j])/1e6})
            j+=1
    return pairs,len(stable)


def command_pairs(rx, tx):
    pending=defaultdict(deque)
    counts=Counter()
    commands=[]
    for t,stop,content in rx:
        command=content.strip()
        if command in {'START','CANCEL','STATUS','DUMP'}:
            pending[command].append(stop)
            commands.append((stop,command))
            counts[command]+=1
    matches=[]
    for t,end,content in tx:
        if not content.startswith('ACK '):
            continue
        vals=parse_values(content)
        queue=pending[vals.get('cmd')]
        if queue and queue[0] <= t:
            command_end=queue.popleft()
            matches.append({'cmd':vals['cmd'],'input_end_ms':command_end/1e6,'ack_begin_ms':t/1e6,
                            'lag_ms':(t-command_end)/1e6,'ok':vals.get('ok')})
    return matches,counts,{name:len(queue) for name,queue in pending.items() if queue},commands


def inspect(out):
    raw=(out/'uart.raw').read_bytes().decode('ascii',errors='replace')
    lines=raw.splitlines()
    kinds=defaultdict(list)
    for line in lines:
        parts=line.split(maxsplit=1)
        if parts:
            kinds[parts[0]].append(parse_values(line))
    end, signals=vcd_signals(out/'native.vcd')
    tx=uart_lines(signals.get('USART2_TX',[]))
    rx=uart_lines(signals.get('USART2_RX',[]))
    if tx:
        (out/'uart-vcd.txt').write_text(''.join(row[2]+'\n' for row in tx))
    adc=edges_rise(signals.get('ADC_ACTIVE',[]),start=100e6)
    flash=[]
    after=None
    for t,v in signals.get('FLASH_ACTIVE',[]):
        if v: after=t
        elif after is not None:
            flash.append((after,t))
            after=None
    exports=[]
    begin=None
    for t,stop,c in tx:
        fields=parse_values(c)
        if c.startswith('ACK ') and fields.get('cmd')=='DUMP' and fields.get('ok')==1: begin=t
        if c.startswith('DUMP_END ') and begin is not None:
            exports.append((begin,stop))
            begin=None
    pairs,physical=key_pairs(signals)
    for key in pairs:
        t=key['start_ms']*1e6
        key['during_export']=any(a <= t <= b for a,b in exports)
        key['during_flash']=any(a <= t <= b for a,b in flash)
    matches, counts, pending, commands=command_pairs(rx,tx)
    flood=[]
    ref=kinds['LIVE'][0].get('slot',0) if kinds['LIVE'] else 0
    for at,frequency in ((140,2),(155,10),(171,30),(186,60),(201,100),(217,200)):
        low=ref+at*1000
        high=low+9000
        reached=[m for m in matches if m['cmd']=='STATUS' and low<=m['input_end_ms']<high]
        sent=sum(low<=t/1e6<high and name=='STATUS' for t,name in commands)
        flood.append({'start_after_first_live_s':at,'requested_hz':frequency,'wire_commands':sent,'paired_ack':len(reached),
                      'lag':dist([m['lag_ms'] for m in reached]) if sent==len(reached) else None})
    summary={
        'span_vcd_ms':end/1e6,'live_first':kinds['LIVE'][0] if kinds['LIVE'] else {},'live_last':kinds['LIVE'][-1] if kinds['LIVE'] else {},
        'busy_us':dist([x['busy'] for x in kinds['LOAD'] if 'busy' in x]),
        'load_last':kinds['LOAD'][-1] if kinds['LOAD'] else {},'stats':kinds['STAT'],'memory':kinds['MEM'],
        'results':kinds['RESULT'],'storage':kinds['STORE'],'health':kinds['SENSOR'],'first_sample':kinds['FIRST'],
        'adc_vcd_period_ms':dist(differences(adc,1e6)), 'flash_vcd_width_us':dist([(b-a)/1e3 for a,b in flash]),
        'key_pairs':pairs, 'physical_events':physical,'key_vcd_latency_ms':dist([k['lag_ms'] for k in pairs]),
        'keys_during_export':sum(k['during_export'] for k in pairs),'keys_during_flash':sum(k['during_flash'] for k in pairs),
        'export_ms':dist([(b-a)/1e6 for a,b in exports]), 'command_counts':counts,'pending_acks':pending,
        'uart_ack_latency_ms':dist([m['lag_ms'] for m in matches]),'load_steps':flood,
        'journal':flash_pages(lines,out),'dump_ends':kinds['DUMP_END'],
        'source_sha256':json.loads((out/'plan.json').read_text())['hashes']}
    (out/'measurements.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    (out/'uart-latencies.json').write_text(json.dumps(matches,indent=2)+'\n')
    print(out.name, json.dumps({k:summary[k] for k in ('span_vcd_ms','live_last','load_last','memory','adc_vcd_period_ms','flash_vcd_width_us','key_vcd_latency_ms','keys_during_export','keys_during_flash','command_counts','pending_acks')},ensure_ascii=False))
    return summary

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('runs',type=Path,nargs='+')
    for path in parser.parse_args().runs:
        inspect(path)
