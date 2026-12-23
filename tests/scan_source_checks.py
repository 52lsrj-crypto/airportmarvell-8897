from pathlib import Path
root = Path(__file__).resolve().parents[1] / 'kext/Marvell8897AirportNative'
scan = (root / 'hal_mw8897/scan.cpp').read_text()
hal = (root / 'hal_mw8897/Marvell8897.cpp').read_text()
wcl = (root / 'overlay/AirportMarvell/WCL/WCL.cpp').read_text()
v2 = (root / 'overlay/AirportMarvell/AirportMarvellV2.cpp').read_text()
checks = {
    'no heuristic completion skip': 'scanSkipCompletion' not in wcl,
    'completion validates ticket': 'mwAcceptWclScan(scanGeneration, *event)' in wcl,
    'finish retires ticket': 'mwFinishWclScan(scanGeneration)' in wcl,
    'disable cancels scan epoch': 'fSoftc.scanLife.disable();' in hal,
    'warm reopen restores availability': 'wasClosed && fSoftc.radioUp' in hal and 'IEEE80211_EVT_DRIVER_READY' in hal,
    'old results guarded': 'if (!mwScanLive()) return 0;' in scan,
    'failed sweep terminal': 'mwNotifyScan(false);' in scan,
    'empty sweep terminal': 'mwNotifyScan(fSoftc.scanLife.committed);' in scan,
    'retry preserved': 'mwDeferRefresh();' in scan,
    'PM-on actually enables': 'enableAdapter(bsdInterface);' in v2[v2.index('void AirportMarvell::setPowerStateOn()'):],
}
for name, ok in checks.items():
    if not ok:
        raise SystemExit('FAIL integration: ' + name)
print('PASS scan integration source guards:', len(checks))
