"""Current authority contract, unlike historical source-string tests."""
from pathlib import Path
import re
root=Path(__file__).resolve().parents[1]
production=[*root.glob('*.h'),*root.glob('*.ino')]
allcode='\n'.join(p.read_text() for p in production)
auto=(root/'BMW_AutoLin.h').read_text()
ino=next(root.glob('*.ino')).read_text()
assert re.findall(r'autoLinEnabled\s*=\s*([^;]+);',allcode)==['false','true','!autoLinEnabled']
assert '#include "BMW_DriverGesture.h"' in auto
assert '#include "BMW_DriverHandoff.h"' not in allcode
assert '#include "BMW_EcoPriority.h"' not in allcode
assert 'autoLinSuspend("WAIT_DAY"' not in auto
assert 'planningUrbanKm(wakeProcessingPending' in ino
assert 'socTarget(planningUrbanKm,' in ino and 'estimate(millis(),car.soc,planningUrbanKm,' in ino
assert 'autoLinVirtualBlocked()' in (root/'BMW_Lin08Inject.h').read_text()
assert 'if(autoLinVirtualBlocked())' in (root/'BMW_RemoteLIN.h').read_text()
assert 'return !autoLinEnabled || lin08PhysicalLast.data[2]!=0 || !autoLinPostPressReady();' in auto
assert 'driver_gesture_v1' in (root/'BMW_LogicTrace.h').read_text()
assert 'FW_VERSION = "2.9.23"' in ino
print('PASS current authority source contract')
