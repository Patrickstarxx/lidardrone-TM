"""Explicit offline-only test of the pinned simulation copy. No master or launch."""
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import tempfile
import xmlrpc.client

import yaml

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1]/'src/controller/src/offb_NAV.cpp'
PIN = '816243aaccd2573d0409245ade07f29135b87c570cd893831f271a343c5f3026'
ROUTE = 'aaf3104251ede8f4f79aaaa1826abdd99602424ca9bab27e718edf81b4350fa8'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def pinned(data, expected):
    if sha(data) != expected:
        raise ValueError('input SHA256 mismatch')
    return data.decode('utf-8')


def edit(data):
    original = pinned(data, PIN)
    out = original
    for anchor, insertion in [
        ('\t// 首次调用时加载数据',
         '\tstatic bool exhausted = false;\n'
         '\tstatic geometry_msgs::PoseStamped terminal_goal;\n'
         '\tif (exhausted) return terminal_goal;\n'),
        ('\t  index++;',
         '\t  if (goal.header.frame_id == "invalid") {\n'
         '\t    terminal_goal = goal;\n'
         '\t    exhausted = true;\n'
         '\t    return terminal_goal;\n'
         '\t  }\n'),
        ('\t\tROS_WARN("No more valid waypoints");',
         '\t\tterminal_goal = goal;\n'
         '\t\texhausted = true;\n')]:
        if out.count(anchor)!=1:
            raise ValueError('non-unique edit anchor')
        out = out.replace(anchor, insertion+anchor)
    anchor = '\t\tROS_WARN("No more valid waypoints");'
    return out.replace(anchor,anchor+'\n\t\treturn terminal_goal;')


def reader(text):
    return text[text.index('geometry_msgs::PoseStamped getNextNavGoal()'):text.index('\nbool goalReached(')]


def probe(folder, text, modes, baseline=False):
    folder.mkdir()
    (folder/'reader.inc').write_text(reader(text))
    libraries=shlex.split(subprocess.check_output(
        ['pkg-config','--cflags','--libs','xmlrpcpp','rostime'], text=True))
    # No original executable or full controller is run. Baseline stops after
    # the six valid records; never call its undefined end branch.
    command=['g++','-std=c++14','-O1','-fsanitize=undefined','-fno-sanitize-recover=all',
             '-Wreturn-type' if baseline else '-Werror=return-type', '-I',str(folder),
             str(HERE/'terminal_probe.cpp'),'-o','unit',*libraries]
    with (folder/'compiler.log').open('w') as log:
        subprocess.run(command,cwd=folder,stderr=log,check=True)
    results=[]
    for name,rows in modes.items():
        packet=xmlrpc.client.dumps((rows,))
        packet=packet[packet.index('<value>'):packet.rindex('</value>')+8]
        result=subprocess.run(['./unit',name],cwd=folder,input=packet,text=True,
                              stdout=subprocess.PIPE,check=True,timeout=10)
        results.append(result.stdout.strip())
    return results


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulation-unit-only',action='store_true',required=True)
    parser.add_argument('--reference-binary',type=Path,required=True)
    args=parser.parse_args()
    binary=args.reference_binary.resolve(strict=True)
    if binary.name!='offb_NAV' or not binary.is_file():
        parser.error('expected existing offb_NAV reference for hash check only')
    original=SOURCE.read_bytes()
    modified=edit(original)
    rows=yaml.safe_load(pinned((HERE/'wide.yaml').read_bytes(), ROUTE))
    default_hash=sha(binary.read_bytes())
    src=original.decode('utf-8')
    try:
        edit(original+b'\n')
    except ValueError:
        pass
    else:
        raise ValueError('hash drift accepted')
    run=Path(tempfile.mkdtemp(prefix='grid-terminal-',dir='/tmp'))
    print(run,flush=True)
    (run/'offb_NAV.cpp').write_text(modified)
    (run/'guard.diff').write_text(''.join(difflib.unified_diff(src.splitlines(True),
        modified.splitlines(True),fromfile='original',tofile='simulation-copy')))
    if modified[:modified.index(reader(modified))]!=src[:src.index(reader(src))] or not modified.endswith(src[src.index('\nbool goalReached('):]):
        raise ValueError('change outside reader')
    results=probe(run/'baseline',src,{'baseline':rows},True)
    results+=probe(run/'guarded',modified,{'wide':rows,'no_marker':rows[:-1],'empty':[]})
    if SOURCE.read_bytes()!=original or sha(binary.read_bytes())!=default_hash:
        raise ValueError('reference changed')
    record=dict(source_sha256=PIN,copy_sha256=sha((run/'offb_NAV.cpp').read_bytes()),
                route_sha256=ROUTE,binary=str(binary),binary_sha256=default_hash,
                source_and_binary_unchanged=True,hash_drift_rejected=True,checks=results,
                repeated_end_reads_each=10000,scope='isolated getNextNavGoal only',
                flight_ready=False)
    report=json.dumps(record,indent=2)
    (run/'report.json').write_text(report+'\n')
    print(report)


if __name__=='__main__':
    main()
