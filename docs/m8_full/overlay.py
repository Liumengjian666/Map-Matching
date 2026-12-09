"""Adapter-only edits to the frozen M8 offline runner."""
from pathlib import Path
import sys

src, out = map(Path,sys.argv[1:])
code = src.read_text()

def replace_once(before, after):
    global code
    if code.count(before)!=1:
        raise ValueError('Frozen runner source does not match '+repr(before))
    code = code.replace(before, after)

replace_once('#include <deque>', '#include <deque>\n#include <thread>')
replace_once('    std::string scan_file;',
'''    const int expected_scans = std::stoi(t10::option("M8_FULL_SCAN_COUNT","0"));
    need(expected_scans>=0,"invalid expected scan count");
    const auto max_frames = expected_scans ? expected_scans : 1200;
    const int wait_seconds = std::stoi(t10::option("M8_INPUT_WAIT_S","0"));
    auto wait_log=file(out/"asset_wait.csv","frame,stamp_ns,wait_ms");
    std::string scan_file;''')
replace_once('      const auto total_begin=Clock::now();\n      need(frame<1200 && ns>last_scan,"scan time order or frame budget");',
'''      need(frame<max_frames && ns>last_scan,"scan time order or frame budget");
      double wait_ms = 0.0;
      if (wait_seconds > 0 && !fs::exists(dir/scan_file)) {
        const auto wait_begin = Clock::now();
        const auto deadline = wait_begin+std::chrono::seconds(wait_seconds);
        while (!fs::exists(dir/scan_file) && Clock::now()<deadline)
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        need(fs::exists(dir/scan_file),"timed out waiting for ordered input " + scan_file);
        wait_ms = elapsed(wait_begin)*1000;
      }
      wait_log<<frame<<','<<ns<<','<<wait_ms<<'\\n';
      const auto total_begin=Clock::now();''')
replace_once('        chosen=m8::sampler(*ndt,scan,pred,m1_method,m1_seed,rms_lambda);',
'''        if (ndt) chosen=m8::sampler(*ndt,scan,pred,m1_method,m1_seed,rms_lambda);
        else chosen.selected=scan;''')
replace_once('''        base=ndt->getFinalTransformation();
        iter=ndt->getFinalNumIteration();
        probability=ndt->getTransformationProbability();
        converged=ndt->hasConverged();''',
'''        if (ndt) {
          base=ndt->getFinalTransformation();
          iter=ndt->getFinalNumIteration();
          probability=ndt->getTransformationProbability();
          converged=ndt->hasConverged();
        }''')
replace_once('    need(frame>=1&&!has_imu&&imu.eof()&&scans.eof(),"incomplete causal window");',
'''    need(frame>=1&&!has_imu&&imu.eof()&&scans.eof(),"incomplete causal window");
    need(!expected_scans || frame==expected_scans,"incomplete declared scan count");''')
out.write_text(code)
