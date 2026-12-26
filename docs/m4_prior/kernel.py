from pathlib import Path
s=(Path.home()/'m4_resp_ws/run/build/kernel.cpp').read_text()
before='for(auto&v:leaves){count+=v.n;v.alpha*=.45*Vbox/covered;}'
after="""const bool uniform=std::getenv("UNIFORM101")!=nullptr;
 assert(!split && !legacy && !leaves.empty() && leaves.size()==size_t(legal));
 long double mass=0;
 for(auto&v:leaves){
   count+=v.n;
   double prev=v.alpha;
   if(uniform) v.alpha=(prev/v.n)*(.45*Vbox/leaves.size());
   else v.alpha*=.45*Vbox/covered;
   mass+=(long double)v.alpha*v.n/(prev*(.45*Vbox));
 }
 std::cout<<std::setprecision(17)<<"prior101 "<<uniform<<" "<<legal<<" "<<covered<<" "<<mass<<std::endl;
 assert(std::abs(mass-1)<=1e-10L);"""
assert s.count(before)==1
Path('../../run/build/kernel.cpp').write_text(s.replace(before,after))
