#pragma once
struct Receipt {double start,end,ms,mass;int it,moves,hits,fine,queries;};
void build8(const float*,int,int,bool,const char*);
Receipt align8(const float*,int,int,const float*,float*);
void check8();
