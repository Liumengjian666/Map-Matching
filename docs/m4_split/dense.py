from pathlib import Path
def edit(name,*pairs):
 p=Path('run')/name
 s=p.read_text()
 for a,b in pairs:
  assert a in s,a
  s=s.replace(a,b,1 if a=="identity_accumulator.huber_delta =" else -1)
 p.write_text(s)
for name in ['trace.hpp','direction.hpp']:
 (Path('run')/name).write_bytes((Path('docs/m2_r2_native')/name).read_bytes())
edit('trace.hpp',('struct ObservedAccumulator : Accumulator {','struct ObservedAccumulator : Accumulator {\n  Accumulator dense; SupportCounts ignored;'),('Accumulator::merge(b);','Accumulator::merge(b); dense.merge(b.dense);'))
edit('observed_optimizer.hpp',('MatchTrace* trace=nullptr;', 'size_t dense_size=0; MatchTrace* trace=nullptr;'))
edit('observed_optimizer.cpp',
 ('local_acc.support','(i<dense_size?local_acc.support:local_acc.ignored)'),
 ('identity_accumulator.huber_delta =','identity_accumulator.dense.huber_delta = identity_accumulator.huber_delta ='),
 ('if(i%2==0){','if(i>=dense_size)continue;\n          local_acc.dense.add(r,&J);\n          if(i%2==0){'),
 ('entry.H=*H;', 'entry.H=total.dense.H;'),('entry.b=*b;', 'entry.b=total.dense.b;'),('entry.count=total.count;', 'entry.count=total.dense.count;'))
edit('closure_localizer.cpp',
 ('solve.trace=&live_trace->trace;', '''solve.dense_size=fine_points.size();
        for(size_t i=0;i<fine_points.size();++i)
          if((chosen[i]-fine_points[i]).squaredNorm()!=0)throw std::runtime_error("prefix");
        solve.trace=&live_trace->trace;'''),
 ('frame.fitted,matcher.stats.selected,count==1','frame.fitted,matcher.stats.fine,count==1'))
