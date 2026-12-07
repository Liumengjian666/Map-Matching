#!/usr/bin/env python3
"""Link the frozen M3 research frontend against the author's compiled map library."""
from pathlib import Path
import shlex
import shutil
import subprocess
import sys


def modify(text, a, b):
    if text.count(a) != 1:
        raise ValueError(f"Missing frozen anchor {a}")
    return text.replace(a,b)


def main():
    old, root, out = (Path(p).resolve() for p in sys.argv[1:])
    out.mkdir(parents=True,exist_ok=True)
    for path in old.iterdir():
        if path.name=="causal":
            continue
        if path.is_dir():
            shutil.copytree(path,out/path.name,dirs_exist_ok=True)
        else:
            shutil.copy2(path,out/path.name)
    shutil.copy2(Path(__file__).with_name("m3_r2.hpp"),out)
    code=(out/"causal.cpp").read_text()
    code=modify(code,'#include "m3.hpp"','#include "m3.hpp"\n#include "m3_r2.hpp"')
    code=modify(code,'    if(argc==4 && std::string(argv[1])=="m3-fixed")',
                '    if(argc==6 && std::string(argv[1])=="m3r2-fixed") return m3r2::fixed(argv[2],argv[3],argv[4],std::stod(argv[5]));\n'
                '    if(argc==4 && std::string(argv[1])=="m3-fixed")')
    code=modify(code,'    std::unique_ptr<m3::Observation> m3_observation;',
                '    std::unique_ptr<m3r2::Observation> m3_observation;')
    code=modify(code,'std::make_unique<m3::Observation>(out,target,','std::make_unique<m3r2::Observation>(out,')
    code=modify(code,'            m2_observation->donated,m2_observation->latest_pre);','            m2_observation->latest_pre);')
    (out/"causal.cpp").write_text(code)
    compiler=(out/"compiler.sh").read_text()
    compiler=modify(compiler,'-std=c++17','-std=c++2a -fconcepts -DMODE_LPP -I'+shlex.quote(str(root/"bievr_install/include")))
    flags=' '.join(shlex.quote(x) for x in [
        "-L"+str(root/"bievr_install/lib"), "-Wl,-rpath,"+str(root/"bievr_install/lib"),
        "-Wl,-rpath-link,"+str(root/"ceres_install/lib"),"-lbievr_lio","-ltbb","-lglog"])
    compiler=modify(compiler,'-lcrypto -o','-lcrypto '+flags+' -o')
    (out/"compiler.sh").write_text(compiler)
    subprocess.run(["bash",str(out/"compiler.sh"),str(out)],check=True)


if __name__=="__main__":
    main()
