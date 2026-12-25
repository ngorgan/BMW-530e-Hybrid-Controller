#!/usr/bin/env python3
"""Read-only MQTT subscriber: keeps raw LIN08 diagnostics apart from dashboard."""
import collections
import json
import os
import time
from pathlib import Path
import paho.mqtt.client as mqtt

root = Path.home() / 'BMW530e_Dashboard_NET1'
config = Path(os.environ.get('BMW_DASHBOARD_CONFIG', str(root / 'config.json')))
cfg = json.loads(config.read_text(encoding='utf-8'))
folder = root / 'captures'
folder.mkdir(parents=True, exist_ok=True)
path = folder / 'LIN08_RAW_2.9.35.jsonl'
mode_path = folder / 'MODE_INTENT_2.9.35.jsonl'
# Preserve the new control fields independently of the installed dashboard's
# CSV/event schema. Read-only telemetry; no MQTT commands or new broker ACL.
mode_fields = (
    'fw','ms','seq','day_key','session','valid','decision_ready','request','traffic','reason',
    'speed','rpm','soc','cycle','urban_cycle_km','v_sport','v_ev','car_mode','car_mode_fresh',
    'car_mode_serial','mode_intent','intent_qualified','ev_return_state','ev_after_return',
    'lin_verify','lin_verify_target','lin_verify_before','lin_verify_frames','auto_state',
    'auto_attempts','auto_tx','auto_failures','auto_enabled','driver_d2',
    'adaptive_ev_level','adaptive_sport_level','adaptive_ev_early','adaptive_ev_useful',
    'adaptive_sport_early','adaptive_sport_useful','glide_diag_v1','dayplan_diag_v1','reset_reason','dropped')

counts = collections.Counter()
try:
    client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
                         client_id='bmw-lin08-raw-collector-2931', protocol=mqtt.MQTTv311)
except AttributeError:
    client = mqtt.Client(client_id='bmw-lin08-raw-collector-2931', protocol=mqtt.MQTTv311)
client.username_pw_set(cfg['mqtt_user'], cfg['mqtt_password'])
client.reconnect_delay_set(min_delay=1, max_delay=30)

def on_connect(c, u, f, rc, properties=None):
    if str(rc) in ('0','Success'):
        c.subscribe('bmw/esp/telemetry', qos=0)
        print('MQTT conectat; fisier:', path, flush=True)
    else:
        print('MQTT refuzat:', rc, flush=True)

def on_message(c, u, m):
    try:
        d = json.loads(m.payload)
        if not isinstance(d, dict):
            return
        if d.get('kind') == 'shadow_trace' and d.get('fw') == '2.9.35':
            row = {'server_rx_utc': time.time()}
            row.update({k: d[k] for k in mode_fields if k in d})
            with mode_path.open('a', encoding='utf-8') as f:
                f.write(json.dumps(row, separators=(',',':'))+'\n')
            return
        if d.get('raw_fw') != '2.9.35':
            return
        if d.get('kind') == 'lin08_uart_stats_v1':
            with (folder / 'LIN08_UART_STATS_2.9.35.jsonl').open('a', encoding='utf-8') as f:
                f.write(json.dumps({'server_rx_utc':time.time(),**d}, separators=(',',':'))+'\n')
            a,b,c,e=d['seen']
            print('UART0 ready:',d['uart0_ready'],'pasiv OK/ERR:',a,b,'slot OK/ERR:',c,e,
                  'erori %:',round(100*b/max(1,a+b),2),round(100*e/max(1,c+e),2),
                  'rezultate:',d.get('uart_result_counts'), 'snapshot:',d.get('uart_snapshots'),
                  'flag:',d.get('uart_flag_counts'),flush=True)
            return
        if d.get('kind') != 'lin08_raw_v1':
            return
        cat, edges = d['category'], d['edges']
        if type(cat) is not int or cat not in range(4) or not isinstance(edges,list) or len(edges)>160:
            return
        if not all(type(v) is int and 0<=v<=11301 for v in edges):
            return
        with path.open('a', encoding='utf-8') as f:
            f.write(json.dumps({'server_rx_utc':time.time(),**d}, separators=(',',':'))+'\n')
        counts[cat]+=1
        print('seq:',d.get('seq'),'pasiv OK/ERR, slot OK/ERR:',[counts[i] for i in range(4)],flush=True)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        print('RAW08:',exc,flush=True)

client.on_connect = on_connect
client.on_message = on_message
client.connect_async('127.0.0.1', 1883, keepalive=30)
client.loop_forever(retry_first_connection=True)
