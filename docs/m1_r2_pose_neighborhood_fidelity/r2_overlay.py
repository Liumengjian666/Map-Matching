"""Enable neighborhood arms only on the frozen native input path."""
def modify(cpp, once):
    cpp=once(cpp,'#include "r2_common.hpp"','#include "r2_common.hpp"\n#include "r2_selection.hpp"\n#include "r2_fixed.hpp"')
    cpp=once(cpp,'    if(argc==4 && std::string(argv[1])=="m1-fixed")',
        '    if(argc==4 && std::string(argv[1])=="r2-fixed") return r2::fixed(argv[2],argv[3]);\n    if(argc==4 && std::string(argv[1])=="m1-fixed")')
    cpp=once(cpp,'    const unsigned m1_seed=std::stoul(t10::option("M1_SEED","7"));',
        '''    const unsigned m1_seed=std::stoul(t10::option("M1_SEED","7"));
    const bool r2_on=m1_method=="R2_FIXED"||m1_method=="R2_ADAPT";''')
    cpp=once(cpp,'(m1_method=="M1" || m1_method=="VOXEL" || m1_method=="RANDOM")),',
                 '(r2_on || m1_method=="M1" || m1_method=="VOXEL" || m1_method=="RANDOM")),')
    cpp=once(cpp,'    auto* ndt=gicp_baseline?nullptr:new m1::Matcher(target);',
                 '    auto* ndt=gicp_baseline?nullptr:new r2::Matcher(target);')
    cpp=once(cpp,'selection_ms,query_ms,queries,worst,weak,fallback,map_updates,ndt_ms\\n";',
                 'selection_ms,query_ms,queries,worst,weak,fallback,map_updates,ndt_ms,budget,radius,risk_m,curvature,score_gap,score_error,reallocated,status\\n";')
    cpp=once(cpp,'        m1::Selection chosen;\n        if(m1_method!="OFF") chosen=m1::select(*ndt,scan,pred,m1_method,m1_fraction,m1_seed,true);',
                 '''        m1::Selection chosen;
        r2::Selection checked;
        if(r2_on) {
          checked=r2::select(*ndt,scan,pred,m1_method=="R2_ADAPT");
          chosen=std::move(checked.scan);
        } else if(m1_method!="OFF") chosen=m1::select(*ndt,scan,pred,m1_method,m1_fraction,m1_seed,true);''')
    cpp=once(cpp,"<<elapsed(align_start)*1000<<'\\n'<<std::flush;",
        """<<elapsed(align_start)*1000<<','<<(r2_on?checked.budget:double(actual_scan->size())/scan->size())<<','
          <<checked.radius<<','<<checked.risk_m<<','<<checked.secant_curvature<<','<<checked.score_gap<<','
          <<checked.error_difference<<','<<checked.reallocation<<','<<(r2_on?checked.status:"R1")<<'\\n'<<std::flush;""")
    return cpp
