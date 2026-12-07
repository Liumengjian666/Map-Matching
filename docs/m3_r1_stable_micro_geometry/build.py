#!/usr/bin/env python3
"""Build an isolated M3 overlay on a generated, frozen M2 executable."""
import argparse
from pathlib import Path
import shutil
import subprocess


def replace(source, before, after):
    if source.count(before) != 1:
        raise ValueError(f"Frozen anchor missing: {before}")
    return source.replace(before, after)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("m2_build", type=Path)
    parser.add_argument("m2_docs", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    shutil.copytree(args.m2_build, out, ignore=shutil.ignore_patterns("causal"), dirs_exist_ok=True)
    pipeline = (args.m2_docs / "m2_pipeline.hpp").read_text()
    pipeline = replace(pipeline, "  double capture_ms=0.;", "  double capture_ms=0.;\n  Result latest_pre;")
    pipeline = replace(pipeline, "    const auto result=evaluate(input);",
                       '    const auto result=evaluate(input);\n    if(std::string_view(stage)=="PRE") latest_pre=result;')
    pipeline = replace(pipeline, "      const auto moments=map.moments(*cloud,prediction);",
                       "      donated=map.moments(*cloud,prediction);\n      const auto& moments=donated;")
    (out / "m2_pipeline.hpp").write_text(pipeline)
    shutil.copy2(Path(__file__).with_name("m3.hpp"), out)
    source = (out / "causal.cpp").read_text()
    source = replace(source, '#include "m2_fixed.hpp"', '#include "m2_fixed.hpp"\n#include "m3.hpp"')
    source = replace(source, '    if(argc==4 && std::string(argv[1])=="m2-fixed")',
                     '    if(argc==4 && std::string(argv[1])=="m3-fixed") return m3::fixed(argv[2],argv[3]);\n'
                     '    if(argc==4 && std::string(argv[1])=="m2-fixed")')
    source = replace(source, '    std::unique_ptr<m2::Observation> m2_observation;',
                     '    std::unique_ptr<m2::Observation> m2_observation;\n    std::unique_ptr<m3::Observation> m3_observation;')
    anchor = '        t10::option("M2_FINE_TILE",""),m1_method!="OFF");\n    }'
    source = replace(source, anchor, anchor + '''
    if(t10::option("M3_ENABLE","0")=="1"){
      need(bool(m2_observation)&&m1_method=="OFF","M3 requires M2 and the full frozen input");
      m3_observation=std::make_unique<m3::Observation>(out,target,t10::option("M3_PATCHES",""),
        t10::option("M3_VISUAL","0")=="1");
    }''')
    anchor = '        const auto align_start=Clock::now();\n        tracker.correct(stamp,actual_scan);'
    source = replace(source, anchor, '''        if(m3_observation) m3_observation->before(frame,ns,pred,*scan,*raw,
            m2_observation->donated,m2_observation->latest_pre);
''' + anchor)
    (out / "causal.cpp").write_text(source)
    subprocess.run(["bash", str(out / "compiler.sh"), str(out)], check=True)


if __name__ == "__main__":
    main()
