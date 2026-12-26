  // Twice the centered discrepancy times cell size, in integer lattice units.
  auto xyz=[](int i){
   unsigned u=raw[i];
   return std::array<int,3>{int(u%804),int(u/804%804),int(u/(804*804))};
  };
  int lone=-1, firstId=-1;
  long long d[3]={};
  if(b.n%2){
   lone=std::min_element(first,first+b.n)->i;
   mark[lone]=b.up;
   auto s=xyz(lone);
   for(auto it=first;it!=first+b.n;++it){
    auto x=xyz(it->i);
    for(int a=0;a<3;++a)d[a]+=b.up?s[a]-x[a]:x[a]-s[a];
   }
  }
  U h=0;
  for(auto it=first;it!=first+b.n;++it){
   if(it->i==lone)continue;
   if(firstId<0){firstId=it->i;h=it->h;continue;}
   auto x=xyz(firstId),y=xyz(it->i);
   long long dot=0;
   for(int a=0;a<3;++a)dot+=d[a]*(x[a]-y[a]);
   bool left=dot<0||(dot==0&&h<it->h);
   mark[left?firstId:it->i]=1;
   for(int a=0;a<3;++a)d[a]+=(left?b.n:-b.n)*(x[a]-y[a]);
   firstId=-1;
  }
  assert(firstId==-1);
