"""Actual collector handler, synthetic messages only, no MQTT broker."""
import ast,json,tempfile,time,collections
from pathlib import Path
from types import SimpleNamespace
root=Path(__file__).resolve().parents[1]
tree=ast.parse((root/'colecteaza_lin08_raw.py').read_text())
nodes=[n for n in tree.body if
       (isinstance(n,ast.FunctionDef) and n.name=='on_message') or
       (isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='mode_fields' for t in n.targets))]
with tempfile.TemporaryDirectory() as d:
    folder=Path(d)
    ns=dict(json=json,time=time,folder=folder,path=folder/'raw.jsonl',
            mode_path=folder/'mode.jsonl',counts=collections.Counter())
    exec(compile(ast.Module(body=nodes,type_ignores=[]),'collector_handler','exec'),ns)
    def send(row):
        ns['on_message'](None,None,SimpleNamespace(payload=json.dumps(row)))
    send({'kind':'shadow_trace','fw':'2.9.30','mode_intent':'NORMAL_EV'})
    assert not ns['mode_path'].exists()
    send({'kind':'shadow_trace','fw':'2.9.35','mode_intent':'NORMAL_EV',
          'intent_qualified':True,'adaptive_ev_level':2,'speed':10,'glide_diag_v1':[1,1,1,0]})
    row=json.loads(ns['mode_path'].read_text())
    assert row['intent_qualified'] and row['adaptive_ev_level']==2 and row['speed']==10 and row['glide_diag_v1']==[1,1,1,0]
    send({'kind':'lin08_uart_stats_v1','raw_fw':'2.9.35','uart0_ready':1,'seen':[10,1,3,0]})
    assert (folder/'LIN08_UART_STATS_2.9.35.jsonl').exists()
    send({'kind':'lin08_raw_v1','raw_fw':'2.9.35','category':0,'edges':[10,100],'seq':1})
    assert ns['path'].exists()
print('PASS collector version filtering, intent trace and both existing LIN exports')
