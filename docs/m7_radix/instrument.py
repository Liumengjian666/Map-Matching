from pathlib import Path
import sys
file=Path(sys.argv[1])/'causal.cpp'
s=file.read_text()
i=s.index('Cloud::Ptr early85')
p,s=s[:i],s[i:]
for key,name in [(' static std::vector<Bin63>','binStart'),(' std::sort(bins','sorting'),(' static std::vector<int> starts','scanning'),(' Cloud::Ptr scan(new','moving'),(' if(test){','finished')]:
 assert key in s
 s=s.replace(key,' const auto '+name+'=Clock::now();\n'+key,1)
s=s.replace('<<pick_ms<<','<<pick_ms<<\',\'<<1e3*std::chrono::duration<double>(binStart-begin63).count()<<\',\'<<1e3*std::chrono::duration<double>(sorting-binStart).count()<<\',\'<<1e3*std::chrono::duration<double>(scanning-sorting).count()<<\',\'<<1e3*std::chrono::duration<double>(before-scanning).count()<<\',\'<<1e3*std::chrono::duration<double>(finished-moving).count()<<').replace('pick_ms,front_ms','pick_ms,time_read_ms,bin_ms,sort_ms,group_ms,move_ms,front_ms')
file.write_text(p+s)
