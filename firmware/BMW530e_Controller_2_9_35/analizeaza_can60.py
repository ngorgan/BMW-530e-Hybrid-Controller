#!/usr/bin/env python3
"""Sumar offline captură brută K-CAN4, fără decodări BMW nesigure.
Utilizare: python3 analizeaza_can60.py captures/CAN_KCAN4_60s_....csv
"""
import csv
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

def main(path):
    counts=Counter();values=defaultdict(set);first={};last={};seconds=defaultdict(Counter)
    total=0;min_seq=None;max_seq=None;seen_ids=set()
    with path.open(newline='',encoding='utf-8') as f:
        for row in csv.DictReader(f):
            try:
                seq=int(row['seq']);t=int(row['esp_us']);ident=row['id_hex'].strip().upper();
                data=row['data_hex'].strip().upper();dlc=int(row['dlc'])
                if int(ident,16)>0x1FFFFFFF or dlc>8 or t>65000000:continue
                if len(data)!=dlc*2:continue
            except (KeyError,ValueError):continue
            total+=1;counts[ident]+=1
            if len(values[ident])<250:values[ident].add(data)
            first.setdefault(ident,t);last[ident]=t
            seconds[t//1000000][ident]+=1
            min_seq=seq if min_seq is None else min(seq,min_seq)
            max_seq=seq if max_seq is None else max(seq,max_seq)
    q=path.with_suffix('.quality.json')
    print('Fișier:',path,'cadre:',total,'ID-uri distincte:',len(counts),'seq:',min_seq,'..',max_seq)
    if q.is_file():
        d=json.loads(q.read_text(encoding='utf-8'))
        print('Integritate:', 'COMPLETĂ' if d.get('complete') else 'INCOMPLETĂ',
              '| pierderi driver',d.get('twai_missed'),'| coadă',d.get('esp_queue_dropped'),
              '| MQTT',d.get('mqtt_missing_sequence'))
    print('Cadre pe interval de 1 sec (timp software, NU timestamp hardware):')
    for s in sorted(seconds):print(f'  {s:>2}s : {sum(seconds[s].values())} cadre')
    print('\nID       cadre   valori diferite  interval [s]  aprox. Hz')
    for ident,n in counts.most_common():
        duration=(last[ident]-first[ident])/1e6
        hz=n/duration if duration>0.1 else 0
        print(f'0x{ident:<7}{n:>6} {len(values[ident]):>12} '
              f'{first[ident]/1e6:>6.2f}..{last[ident]/1e6:<6.2f}  {hz:>7.1f}')
    print('\nIndicii de reexaminat: 0x112 (HV), 0x3AD (SOC), 0x330/0x3A6 (ODO),'
          ' 0x0A5/0x0F3/0x1A5 (RPM), 0x2BB (distanță).')
    print('Acest rezumat NU atribuie semnificație nouă ID-urilor necunoscute.')

if __name__=='__main__':
    if len(sys.argv)!=2:raise SystemExit('Folosire: python3 analizeaza_can60.py <captura.csv>')
    main(Path(sys.argv[1]))
