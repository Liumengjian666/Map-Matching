"""Valid and intentionally unqualified controls for the range-gap inequality."""
import csv
import itertools
import sys

checks=[
 ("common_plane",0.,.012,True),("true_bump",.08,.015,True),
 ("repeated_doors",0.,.015,True),("noisy_detail",.028,.023,True),
 ("indistinguishable",0.,0.,True),("map_gap",.08,.015,False)]
with open(sys.argv[1],"w",newline="") as f:
 w=csv.writer(f,lineterminator="\n")
 w.writerow(["case","d_m","epsilon_m","qualified","predicted_m2","worst_m2","correct","ambiguous","incorrect","status"])
 for name,gap,bound,valid in checks:
  if not valid:
   w.writerow([name,gap,bound,0,"","","","","","UNKNOWN"]);continue
  grid=[(i-50)*bound/50 for i in range(101)]
  margins=[(e-gap)**2-e**2 for e in grid]
  theoretical=gap*gap-2*bound*abs(gap)
  assert all(result+1e-14>=theoretical for result in margins)
  assert abs(min(margins)-theoretical)<1e-13
  w.writerow([name,gap,bound,1,theoretical,min(margins),sum(x>1e-12 for x in margins),
               sum(abs(x)<=1e-12 for x in margins),sum(x< -1e-12 for x in margins),
               "SUFFICIENT" if theoretical>0 else "NO_STRICT_CERTIFICATE"])
 for e,d in itertools.product([-.026,.012,.028],[-.08,.08]):
  assert abs(((e-d)**2-e**2)-(d*d-2*e*d))<1e-14
