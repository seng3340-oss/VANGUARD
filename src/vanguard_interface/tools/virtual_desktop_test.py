"""Run the two-window synthetic docking test and verify each cycle in vanguard.events."""
import argparse
import csv
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
from collections import Counter
from contextlib import ExitStack
from pathlib import Path
from urllib.error import URLError
from urllib.request import urlopen

from pymongo import MongoClient

ROOT = Path(__file__).resolve().parents[3]
BACKEND = ROOT / 'src/app/backend'
sys.path.insert(0, str(BACKEND))
from app.core.config import get_mongo_config


def port():
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


def stop(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait()


def wait_http(url, process):
    deadline = time.monotonic() + 70
    while process.poll() is None and time.monotonic() < deadline:
        try:
            with urlopen(url, timeout=5) as response:
                if response.status == 200:
                    return
        except (OSError, URLError):
            time.sleep(.25)
    raise RuntimeError('Service unavailable: ' + url)


def audit(events, result):
    cycle = result['cycle']
    scope = result['namespace']
    docs = list(events.find({'payload.cycleId':cycle}, {'kind':1,'payload':1,'topic':1}))
    states = Counter(d['payload']['data'] for d in docs if d['kind']=='task_status')
    expected = Counter(f'{cycle} {s}' for s in ('undock','holding','dock','both_docked'))
    if states != expected or len(docs) != 12:
        raise RuntimeError(f'Incomplete Atlas records for {cycle}: {len(docs)}')
    for r in ('robot2','robot8'):
        for channel, suffix in [('command',''),('result',' done')]:
            data = Counter(d['payload']['data'] for d in docs if d['topic']==f'{scope}/{r}/task/{channel}')
            if data != Counter(f'{cycle} {m}{suffix}' for m in ('undock','dock')):
                raise RuntimeError(f'Atlas payload mismatch: {r} {channel}')
    # Raw topics lack a cycle ID and belong to the run's unique ROS namespace.
    counts = {k: events.count_documents({'topic':scope+'/'+k}) for k in (
        'cam/detect','rosout','robot2/dock_status','robot8/dock_status',
        'detecting/end_situation','detecting/end_situation/response','equipment_test/start')}
    if counts['equipment_test/start'] or not all(v for k,v in counts.items() if k!='equipment_test/start'):
        raise RuntimeError(f'Unexpected Atlas topic counts: {counts}')
    return dict(cycle_records=len(docs), **counts)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=10)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--frontend', type=Path, default=ROOT/'src/app/frontend',
                        help='Frontend directory with installed dependencies')
    args = parser.parse_args()
    if args.runs < 1:
        parser.error('--runs must be positive')
    folder = args.output or Path(tempfile.mkdtemp(prefix='vanguard-virtual-'))
    folder.mkdir(exist_ok=True, parents=True)
    if (folder/'summary.csv').exists():
        parser.error('Choose a fresh output directory')
    print('Results:', folder, flush=True)
    uri, user, password = get_mongo_config()
    api_port, web_port, debug_port = port(), port(), port()
    api = f'http://127.0.0.1:{api_port}'
    web = f'http://127.0.0.1:{web_port}'
    debug = f'http://127.0.0.1:{debug_port}'
    ui_check = Path(__file__).with_name('check_simulator_ui.mjs')

    with ExitStack() as cleanup:
        def start(name, command, *, cwd=ROOT, env=None):
            log = cleanup.enter_context((folder/f'{name}.log').open('w'))
            proc = subprocess.Popen(command, cwd=cwd, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True, env={**os.environ, **(env or {})})
            cleanup.callback(stop, proc)
            return proc

        mongo = cleanup.enter_context(MongoClient(uri, username=user, password=password,
                                                  serverSelectionTimeoutMS=8000))
        mongo.admin.command('ping')
        events = mongo.vanguard.events
        server = start('fastapi', [sys.executable,'-m','uvicorn','app.task_monitor:app',
                                   '--host','127.0.0.1','--port',str(api_port)], cwd=BACKEND)
        wait_http(api+'/health', server)
        mode = 'start' if (args.frontend/'.next/BUILD_ID').exists() else 'dev'
        frontend = start('frontend', ['node','node_modules/next/dist/bin/next',mode,
                                       '--hostname','127.0.0.1','--port',str(web_port)],cwd=args.frontend,
                         env={'VANGUARD_API_URL':api,'NEXT_TELEMETRY_DISABLED':'1'})
        wait_http(web+'/api/tasks/latest', frontend)
        browser = start('browser', ['google-chrome','--no-first-run','--disable-background-networking',
                                     '--disable-dev-shm-usage','--window-position=575,30','--window-size=920,740',
                                     '--user-data-dir='+str(folder/'browser-profile'),
                                     '--remote-debugging-port='+str(debug_port),'--app='+web])
        wait_http(debug+'/json/version', browser)
        def check_ui(*arguments):
            subprocess.run(['node',ui_check,debug,web,*arguments],check=True,timeout=55)
        check_ui()
        report = cleanup.enter_context((folder/'summary.csv').open('x'))
        writer = None
        for i in range(1, args.runs+1):
            name = f'trial-{i:02}'
            proc = start(name, ['/usr/bin/python3','-m','vanguard_interface.docking_task','--simulate-patrol',
                                '--preview','--record-api',api+'/api/events','--slower',('robot2','robot8')[i%2]],
                         env={'ROS_LOG_DIR':str(folder/'ros-logs'),'XDG_STATE_HOME':str(folder/'state')})
            if proc.wait(timeout=85):
                raise RuntimeError('ROS simulation failed; see ' + str(folder/(name+'.log')))
            lines = (folder/(name+'.log')).read_text().splitlines()
            result = json.loads(next(line[5:] for line in lines if line.startswith('PASS ')))
            check_ui(result['cycle'], str(folder/(name+'-ui.png')))
            row = dict(trial=i, **result, **audit(events, result), ui_confirmed=True)
            if writer is None:
                writer = csv.DictWriter(report, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            report.flush()
            print(name, result['cycle'], f"{result['hold_seconds']:.3f}s", 'UI + Atlas OK', flush=True)


if __name__ == '__main__':
    main()
