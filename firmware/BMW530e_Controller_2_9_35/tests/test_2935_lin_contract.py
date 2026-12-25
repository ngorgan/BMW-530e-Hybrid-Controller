from pathlib import Path
root=Path(__file__).resolve().parents[1]
i=(root/'BMW_Lin08Inject.h').read_text(); u=(root/'BMW_LinPanelUart.h').read_text()
sketch=(root/'BMW530e_Controller_2_9_35.ino').read_text()
assert sketch.index('  lin2BridgeSetup();') < sketch.index('  lin3Setup();') < sketch.index('  linPanelUartSetup();')
assert i.count('lin08DecodeEdges(')==1
assert 'const bool rawValid=envelopeOk && lin08Diag.validate(physical);' in i
assert 'lin08NeutralRun.clear();if(lin08CommandActive)lin08Cancel(5)' in i
assert 'if(level==0)linPanelUartBoundary(now);' in i
assert 'linPanelUartBreak();lin08HeaderPhase=1' in i
assert 'linPanelUartHeader(now);' in i and 'linPanelUartArmSnapshot();' in i
assert 'lin08CaptureStart!=diagHeader || uartEpoch!=linPanelUartHeaderEpoch' in i
assert 'uartEpoch!=linPanelUartEpoch' not in i
assert 'lin2Active && lin3HwReady && linPanelUartReady &&' in i
assert 'uart_ll_read_rxfifo' not in u[u.index('static BmwPanelUartSample linPanelUartRead'):]
assert 'UART_BRK_DET_INT_RAW_M' in u and 's.flags!=0' in u
assert 'tcfg.intr_priority=1' in u and 'linIramServiceActive' in u
assert 'esp_rom_gpio_connect_in_signal(LIN2_PIN_RX_PANEL,U0RXD_IN_IDX,false);' in u
assert 'esp_rom_gpio_connect_out_signal' not in u and 'uart_driver_install(' not in u
assert 'UART_NUM_1' in (root/'BMW_LinStudio.h').read_text()
assert 'uart_ll_write_txfifo(hw,lin08TxBytes,9);' in i
prior=(root/'tests/test_2922_contract.py').read_text().replace('FW_VERSION = "2.9.23"','FW_VERSION = "2.9.35"')
exec(compile(prior,'authority contract (version adapted)','exec'), {'__file__':str(root/'tests/test_2922_contract.py')})
print('PASS UART0 snapshot wiring / unchanged protection wiring')
