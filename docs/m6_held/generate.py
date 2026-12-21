from pathlib import Path
b=Path('../../run/build')
s=(b/'oldguide.cpp').read_text()
assert s.count('field.build(p,n,stride);')==1 and s.count(' double ms=')==1
s='''void initValidation(const float*,int,int,const char*);
bool validateSeed(bool,const float*,int,int,const float*,const float*);
'''+s.replace('field.build(p,n,stride);','field.build(p,n,stride);initValidation(p,n,stride,path);')
s=s.replace(' double ms=', ''' d.accepted=validateSeed(d.accepted,p,n,stride,guess,local.data());
 if(!d.accepted){local=Map<const Matrix4f>(guess);shift.setZero();}
 double ms=''')
(b/'guide.cpp').write_text(s)
