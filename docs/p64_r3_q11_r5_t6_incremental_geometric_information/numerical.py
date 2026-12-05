import csv
import math
import sys

cases=[("constant_layer_offset",.10,0.,.03,.03),("reinforced",.10,.04,.03,.03),
       ("cancelled",.10,-.10,.03,.03),("new_detail",0.,.04,.03,.03),
       ("higher_noise",.10,.04,.03,.08),("same_magnitude_reversal",.10,-.20,.03,.03)]
with open(sys.argv[1],"w",newline="") as stream:
    w=csv.writer(stream,lineterminator="\n")
    w.writerow(("case","d_c_m","delta_m","d_f_m","sigma_c","sigma_f","I_c","I_f","increment","same_sigma_identity"))
    for name,coarse,change,sc,sf in cases:
        fine=coarse+change
        ic=coarse**2/(2*sc**2);vf=fine**2/(2*sf**2)
        expected=(2*coarse*change+change**2)/(2*sc**2)
        assert sf!=sc or math.isclose(vf-ic,expected,abs_tol=1e-12)
        w.writerow((name,coarse,change,fine,sc,sf,ic,vf,vf-ic,expected if sf==sc else "NA"))
