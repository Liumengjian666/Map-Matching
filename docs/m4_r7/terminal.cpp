int main(int argc,char**argv){
 if(argc!=2)return 1;
 std::ifstream f(argv[1]);std::string path;
 if(!(f>>path))return 2;
 auto target=load(path);
 Scale coarse(target,1,25),fine(target,.5,25);
 int i;
 std::cout<<std::setprecision(17);
 while(f>>i>>path){
   Pose tc;
   for(int j=0;j<16;++j)if(!(f>>tc(j/4,j%4)))return 3;
   auto src=downsample(load(path));
   int n1=coarse.support(*src,tc);
   auto start=Clock::now();
   int a=coarse.support(*src,tc,true),b=fine.support(*src,tc,true);
   double probe=elapsed(start)*1000;
   start=Clock::now();
   Cloud tmp; fine.setInputSource(src);fine.align(tmp,tc);
   Pose tf=fine.getFinalTransformation();
   int it=fine.getFinalNumIteration();
   double opt=elapsed(start)*1000;
   int n=fine.support(*src,tf);bool ok=fine.valid(tf,n);
   double ms=elapsed(start)*1000;
   std::cout<<"R7 "<<i<<" "<<src->size()<<" "<<n1<<" "<<n<<" "<<it<<" "<<(tc-tf).block<3,1>(0,3).norm()<<" "<<ok<<" "<<a<<" "<<b<<" "<<probe<<" "<<opt<<" "<<ms;
   for(auto m:{tc,tf})for(int j=0;j<16;j++)std::cout<<" "<<m(j/4,j%4);
   std::cout<<std::endl;
 }
}
#endif
