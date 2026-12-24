from pathlib import Path
s=(Path.home()/'m4_open_ws/run/build/kernel.cpp').read_text()
s=s.replace('struct Sum{',Path('conditional.inc').read_text()+'\nstruct Sum{')
s=s.replace('const auto &c=cell(v); tests+=c.num;', '''const Cell* slot=&cell(v); tests+=slot->num;
     if(slot->num>1){
      auto &parent=parent90[slot-table.data()];
      Term90 term;
      if(cond90(leaves[parent.begin],&leaves[slot->begin],slot->num,x,weak90,term)){
       if(term.best<best){best=term.best;fineBest=true;}
       den+=term.a;fm+=term.a;q+=term.a*term.q;b+=term.a*term.b;
       continue;
      }
      slot=&parent;
     }
     const Cell& c=*slot;''')
s=s.replace('mixed=table;', 'parent90=table;mixed=table;').replace('if(!ok)d.setZero();','if(!ok)d.setZero();weak90=d;')
s=s.replace('void check8(){',Path('test.inc').read_text()+'\nvoid check8(){\n test90();')
assert 'if(cond90' in s
Path('../../run/build/kernel.cpp').write_text(s)
with Path('../../run/build/kernel.cpp').open('a') as fp:fp.write(Path('check.inc').read_text())
