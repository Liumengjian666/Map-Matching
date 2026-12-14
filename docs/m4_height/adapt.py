"""Apply only the §57 control to generated §56 sources in run/."""
from pathlib import Path
run=Path('run')
s=Path('docs/m4_split/joint.hpp').read_text()
a=s.index('        if(i<cut){')
b=s.index('        }else{\n          leaves.clear()',a)
c=s.index('        a.valid=true;',b)
s=s[:a]+'        {\n'+s[s.index('          auto& c=counts[i];',a):b]+'        }\n'+s[c:]
s=s.replace('counts(cut)','counts(cloud.size())')
assert 'index.query' not in s and 'if(i<cut)b.info.support.merge' in s
(run/'joint.hpp').write_text(s)
def edit(file,a,b):
 p=run/file
 t=p.read_text()
 assert t.count(a)==1,a
 p.write_text(t.replace(a,b))
edit('observed_optimizer.hpp','size_t dense_size=0;', 'Accumulator first_all; size_t dense_size=0;')
edit('observed_optimizer.cpp','    auto& entry=trace->iterations[trace->size++];',
     '    if(!trace->size)first_all=total;\n    auto& entry=trace->iterations[trace->size++];')
p=run/'closure_localizer.cpp'
s=p.read_text()
a=s.index("        if(mode=='X'&&live_trace")
b=s.index('        bievr::ObservedRegistration solve',a)
s=s[:a]+s[b:]
p.write_text(s)
edit(p.name,"(mode=='B'||mode=='C')","mode=='T'")
edit(p.name,'        const auto fit=solve.computeTransformation(seed);\n        live_trace->frame.fitted=fit;',r'''        const auto fit=solve.computeTransformation(seed);
        if(mode=='X'&&std::set<size_t>{0,40,80,119,159,199}.count(frame_number)){
          splitreg::Joint model{*map,*native.split_index,chosen,fine_points.size(),seed,Eigen::Matrix3d::Identity()};
          const auto batch=model.evaluate(seed,true);
          const auto& f=solve.first_all;
          bievr::Accumulator grouped=batch.dense,ordinary;
          ordinary.huber_delta=.1;
          for(size_t i=fine_points.size();i<batch.rows.size();++i){
            const auto& r=batch.rows[i];
            if(r.valid)ordinary.add(r.real,&r.j);
          }
          grouped.merge(ordinary);
          static std::ofstream out(std::string(std::getenv("SPLIT_DIR"))+"/identity.csv");
          out<<std::setprecision(17)<<frame_number<<','<<trace_stamp<<','<<m2native::hashPoints(fine_points,coarse_points)
             <<','<<f.count<<','<<batch.dense.count<<','<<ordinary.count<<','<<batch.sum.count
             <<','<<f.H.norm()<<','<<f.b.norm()<<','<<f.error_sum;
          for(const auto* v:{static_cast<const bievr::Accumulator*>(&grouped),&batch.sum})
            out<<','<<(v->H-f.H).norm()<<','<<(v->b-f.b).norm()<<','<<std::abs(v->error_sum-f.error_sum);
          out<<std::endl;
        }
        live_trace->frame.fitted=fit;''')
