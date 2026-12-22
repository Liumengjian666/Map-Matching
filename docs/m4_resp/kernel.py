from pathlib import Path
s=(Path.home()/'m4_geo_ws/run/build/kernel.cpp').read_text()
s=s.replace('struct Sum{','const bool linear88=std::getenv("LINEAR88")!=nullptr;\nstruct Sum{')
s=s.replace('cost-=std::log(den);','cost-=linear88?(den-.55):std::log(den);')
s=s.replace('if(den==.55)return;', 'if(!linear88&&den==.55)return;')
s=s.replace('q/=den;b/=den;', 'if(!linear88){q/=den;b/=den;}')
s=s.replace('empty.cost+log(.55)','empty.cost+(linear88?0.:log(.55))').replace('s.cost+log(q)','s.cost+(linear88?q-.55:log(q))')
s=s.replace('double num=(f(move8', '''auto bin=[&](T u){return key(u.topLeftCorner<3,3>()*p+u.topRightCorner<3,1>());};
   assert(bin(move8(t,d))==key(x)&&bin(move8(t,-d))==key(x));
   double num=(f(move8''').replace('/(1+fabs(num))','/std::max(1.,fabs(num))').replace('assert(worst<1e-4)','assert(worst<=1e-5)')
Path('../../run/build/kernel.cpp').write_text(s)
