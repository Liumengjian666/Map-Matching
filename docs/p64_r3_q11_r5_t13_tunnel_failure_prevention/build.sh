#!/usr/bin/env bash
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
out=$(realpath -m "${1:?provide output directory}")
t11=${T13_T11_WORKSPACE:-/home/jian/p64_r3_q11_r5_t11_ws}
legacy="$t11/docs/p64_r3_q11_r5_t11_independent_system_evaluation/build.sh"
# Reuse the original compiler and dependencies with T13 private sources.
python3 "$d/overlay.py" "$t11/run/build" "$out"
python3 - "$legacy" "$d" "$out" <<'PY'
from pathlib import Path
import subprocess,sys
legacy, extension, out = map(Path, sys.argv[1:])
script=legacy.read_text()
begin=script.index("python3 ")
end=script.index("q10=")
script=script[:begin]+'''d='''+str(legacy.parent)+'''
t9=/home/jian/p64_r3_q11_r5_t9_ws/docs/p64_r3_q11_r5_t9_coupled_profile_reuse
t10=/home/jian/p64_r3_q11_r5_t10_ws/docs/p64_r3_q11_r5_t10_event_driven_selective_profile
'''+script[end:]
script=script.replace('common=(-std=c++17','common=(-include '+str(extension/'instrument.hpp')+' -std=c++17')
for tag in ("t9", "t10"):
    if ' -I"$'+tag+'"' not in script:
        raise RuntimeError('upstream include flags changed')
script=script.replace('t9=/home/jian/p64_r3_q11_r5_t9_ws/docs/p64_r3_q11_r5_t9_coupled_profile_reuse', 't9=$(echo /home/jian/p64_r3_q11_r5_t9_ws/docs/*t9_coupled*)')
script=script.replace('d=$(cd "$(dirname "$0")" && pwd)', 'd='+str(legacy.parent))
(out/'compiler.sh').write_text(script)
subprocess.run(['bash',str(out/'compiler.sh'),str(out)],check=True)
profile=[]
for line in script.splitlines():
    if line.startswith('env -u LD_LIBRARY_PATH g++'):
        if ' -c ' in line:
            continue
        line=line.replace('"$out/causal.cpp" "$out/tracker.o" "$out/gicp.o"', repr(str(extension/'profiles.cpp')))
        line=line.replace('-o "$out/causal"', '-o "$out/profiles"')
    profile.append(line)
(out/'profile_compiler.sh').write_text('\n'.join(profile)+'\n')
subprocess.run(['bash',str(out/'profile_compiler.sh'),str(out)],check=True)
PY
