#!/usr/bin/env python3
"""Summarize the frozen replay without using reference positions for decisions."""
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

RUN=Path("run")
OUT=Path(__file__).resolve().parent
WINDOWS={"shield_early":("shield","F",0,200), "shield_late":("shield","F",2524,2624),
         "shield_late_pre_loss":("shield","F",2524,2557),
         "iilabs_east":("iilabs","east",0,169), "iilabs_west":("iilabs","west",0,389),
         "iilabs_turn":("iilabs","turn",0,119)}
POS=["x","y","z"]
Q=["qx","qy","qz","qw"]
STATES=["NORMAL","DEGENERATE_SINGLE","DEGENERATE_MULTI","UNKNOWN"]
COLUMNS=["no_chart","out_of_pixels","empty_mask","effective","nearest","missing_u","missing_v"]
NATIVE_KEYS=POS+Q+["corrections","selected","effective","input"]
EXACT_KEYS=NATIVE_KEYS+["selected_xyz_hash","observation_decision"]

def read(path):
    return pd.read_csv(path,float_precision="round_trip",dtype={"selected_xyz_hash":"UInt64"})

def pull(p,mode,d,s):
    return read(RUN/f"{p}/{mode}/{d}/{s}.csv")

def cut(table,l,r):
    frame=table.frame if "frame" in table else np.arange(len(table))
    return table.loc[(frame>=l)&(frame<r)].reset_index(drop=True)

def compare(off,on,start,end,name,trial,history=False):
    a,b=cut(off,start,end),cut(on,start,end)
    assert len(a)==len(b)==end-start
    fields=(NATIVE_KEYS if history else EXACT_KEYS)+[c for c in ["match_x","match_y","match_z","stamp_ns","stamp","pred_x","pred_y","pred_z"] if c in a and c in b]
    if history:
        # Prediction is an intermediate log field; preserve its export delta
        # separately from equality of registration and fused outputs.
        fields=[c for c in fields if not c.startswith("pred_")]
    trace_delta=(float(np.max(np.linalg.norm(a[["pred_x","pred_y","pred_z"]]-b[["pred_x","pred_y","pred_z"]],axis=1)))
                 if all(c in a and c in b for c in ("pred_x","pred_y","pred_z")) else None)
    mismatch={c:int((~(a[c].eq(b[c])|(a[c].isna()&b[c].isna()))).sum()) for c in fields}
    return dict(window=name,trial=trial,frames=len(a),exact=not any(mismatch.values()),
                max_prediction_export_delta_m=trace_delta,
                max_xyz_delta_m=float(np.max(np.linalg.norm(a[POS]-b[POS],axis=1))),
                max_quaternion_component_delta=float(np.max(np.abs(a[Q]-b[Q]))),
                **{f"{c}_mismatch":v for c,v in mismatch.items()})

def count_direction(tab,name):
    single=tab.first_state.eq(STATES[1])
    pairs=tab.valid_pair.eq(1)
    good=pairs&tab.angle_deg.le(20)
    normal=tab.first_state.eq("NORMAL")
    n=len(tab)
    return dict(window=name,frames=n,**{state:int(tab.first_state.eq(state).sum()) for state in STATES},
                current_coverage_pct=100*single.mean(),last_single_pct=100*tab.last_state.eq(STATES[1]).mean(),
                proposals=int(tab.proposal.sum()),proposal_coverage_pct=100*tab.proposal.mean(),pairs=int(pairs.sum()),
                qualifying_pair_coverage_pct=100*pairs.mean(),good_pairs=int(good.sum()),
                good_pct=float(100*good.sum()/pairs.sum()) if pairs.any() else None, good_all_pct=100*good.mean(),
                angle_median_deg=float(tab.loc[pairs,"angle_deg"].median()) if pairs.any() else None,
                angle_max_deg=float(tab.loc[pairs,"angle_deg"].max()) if pairs.any() else None,
                false_proposals=int(tab.false_proxy.sum()),false_all_pct=100*tab.false_proxy.mean(),
                false_on_unqualified_pct=float(100*tab.false_proxy.sum()/(~single).sum()) if (~single).any() else None,
                normal_proxy_false_pct=float(100*tab.loc[normal,"proposal"].mean()) if normal.any() else None,
                first_valid_min=int(tab.first_effective.min()),first_valid_median=float(tab.first_effective.median()),
                last_h_at_fit=int(tab.last_at_end.sum()),commits=int(tab.updates.sum()))

def compare_runtime():
    contents=[]
    for name,(d,s,l,r) in WINDOWS.items():
        accum={"off":[],"on":[]}
        peak={"off":[],"on":[]}
        for p in (1,2,3):
            bymode={}
            for mode in ("off","on"):
                tab=cut(pull(p,mode,d,s),l,r)
                tok=(RUN/f"{p}/{mode}/{d}/resource.txt").read_text()
                rss=int(re.search(r"Maximum resident set size \(kbytes\): (\d+)",tok)[1])
                peak[mode].append(rss)
                if mode=="on":
                    results=cut(read(RUN/f"{p}/on/{d}/{'shield' if d=='shield' else s+'.csv'}.directions.csv"),l,r)
                    assert len(results)==len(tab)
                    tab["export_ms"]=results.export_ms.to_numpy()
                else:
                    tab["export_ms"]=0.
                tab["core_plus_export_ms"]=tab.core_ms+tab.export_ms
                accum[mode].append(tab)
                bymode[mode]=(tab,rss)
            contents.extend(timing_rows(name,str(p),bymode))
        contents.extend(timing_rows(name,"pooled",{m:(pd.concat(accum[m]),max(peak[m])) for m in ("off","on")}))
    return pd.DataFrame(contents)

def timing_rows(name,trial,by_mode):
    ref=by_mode["off"][0].core_ms
    for mode,(tab,rss) in by_mode.items():
        row=dict(window=name,pair=trial,mode=mode,frames=len(tab),peak_rss_kib=rss)
        for col in ("core_ms","match_ms","select_ms","direction_ms","export_ms","core_plus_export_ms"):
            x=tab[col]
            for key,f in (("mean",x.mean),("median",x.median),("p95",lambda:x.quantile(.95)),("max",x.max)):
                row[f"{col}_{key}"]=f()
        row["core_median_increment_pct"]=100*(tab.core_ms.median()/ref.median()-1)
        row["core_p95_increment_pct"]=100*(tab.core_ms.quantile(.95)/ref.quantile(.95)-1)
        yield row

def matrix_by_keys(row,tag,n):
    h=np.zeros((n,n))
    for r in range(n):
        for c in range(r,n):
            h[r,c]=h[c,r]=row[f"{tag}{r}{c}"]
    return h

def audit_math(raw,frames):
    error_full=error_s=error_rotation=error_axis=asym=0.
    rng=np.random.default_rng(111)
    check=0
    check_count=0
    for _, row in raw.iterrows():
        if row.iter!=0 or row.effective==0:
            continue
        T=np.array([[row[f"T{i}{j}"] for j in range(4)] for i in range(4)])
        H=matrix_by_keys(row,"H",6)
        R=T[:3,:3]
        D=np.zeros((6,6)); D[:3,:3]=R.T/5.; D[3:,3:]=R.T
        W=D.T@H@D
        scale=max(1.,np.linalg.norm(W))
        full=np.linalg.eigvalsh(W)
        assert full.min()>=-1e-10*scale
        rr=W[:3,:3]; cross=W[:3,3:]
        er,vr=np.linalg.eigh(rr)
        keep=er>1e-10*scale
        pinv=(vr[:,keep]/er[keep])@vr[:,keep].T
        schur=W[3:,3:]-cross.T@pinv@cross
        ev,v=np.linalg.eigh(schur)
        assert ev.min()>=-1e-10*scale
        target=frames.loc[(row.scene,int(row.frame))]
        if np.isnan(target.first_S_eig0):
            continue
        ref=np.array([target[f"first_H_eig{i}"] for i in range(6)])
        error_full=max(error_full,np.max(np.abs(ref-full.clip(0,None)))/scale)
        ref=np.array([target[f"first_S_eig{i}"] for i in range(3)])
        error_s=max(error_s,np.max(np.abs(ref-ev.clip(0,None)))/scale)
        if target.first_state==STATES[1]:
            axis=target[[f"first_axis_{i}" for i in "xyz"]].to_numpy(float)
            error_axis=max(error_axis,1-abs(axis@v[:,0]))
            check_count+=1
        q,_=np.linalg.qr(rng.normal(size=(3,3)))
        if np.linalg.det(q)<0:q[:,0]*=-1
        rot=np.zeros((6,6));rot[:3,:3]=rot[3:,3:]=q
        wr=rot@W@rot.T
        rr=wr[:3,:3]; cross=wr[:3,3:]
        er,vr=np.linalg.eigh(rr); keep=er>1e-10*scale
        out=wr[3:,3:]-cross.T@((vr[:,keep]/er[keep])@vr[:,keep].T)@cross
        error_rotation=max(error_rotation,np.linalg.norm(out-q@schur@q.T)/scale)
        asym=max(asym,np.linalg.norm(schur-schur.T)/scale)
        check+=1
    assert max(error_rotation,error_full,error_s,error_axis,asym)<1e-9
    return dict(first_spectral_checks=check,single_axis_checks=check_count,max_full_relative=float(error_full),
                max_schur_relative=float(error_s),max_schur_rotation_relative=float(error_rotation),
                max_axis_sign_invariant_error=float(error_axis),max_schur_asymmetry=float(asym))

def figures(frames,support,rt):
    for name in ("shield_early","shield_late","iilabs_east","iilabs_west","iilabs_turn"):
        x=frames[(frames.window==name)].copy()
        time=(x.stamp-x.stamp.iloc[0])/1e9+(252.4 if name=="shield_late" else 0.)
        fig,ax=plt.subplots(4,1,figsize=(10,8.5),sharex=True)
        for i in range(3):
            ax[0].semilogy(time,x[f"first_S_eig{i}"].clip(lower=1e-10),label=f"Schur {i+1}")
        ax[0].legend(ncol=3)
        ax[0].set_ylabel("Eigenvalue")
        for i in range(6):
            ax[1].semilogy(time,x[f"first_H_eig{i}"].clip(lower=1e-10),label=f"H {i+1}")
        ax[1].legend(ncol=6)
        ax[1].set_ylabel("Scaled 6D spectrum")
        ax[2].scatter(time,x.angle_deg,s=8);ax[2].axhline(20,ls=":",color="gray");ax[2].set_ylabel("Causal error (deg)")
        ax[3].scatter(time,x.first_state.map(dict(zip(STATES,range(4)))),s=6)
        ax[3].set_yticks(range(4),["Normal","Single","Multi","Unknown"])
        ax[3].set_xlabel("Replay time (s)")
        fig.tight_layout()
        fig.savefig(OUT/f"{name}_spectrum_and_direction.png",dpi=125)
        plt.close(fig)
    tail=support[(support.scene=="shield")&(support.frame>=2524)&(support.phase=="first")]
    t=(tail.stamp-tail.stamp.iloc[0])/1e9+252.4
    fig,ax=plt.subplots(3,1,figsize=(10,7.8),sharex=True)
    ax[0].stackplot(t.to_numpy(float),*[tail[c].to_numpy(float) for c in COLUMNS[:4]],labels=["No chart","Outside image","No valid pixel","Valid residual"],alpha=.8)
    ax[0].legend(ncol=2,loc="lower left");ax[0].set_ylabel("ID points")
    for col,label in (("effective","Valid residual"),("missing_u","Missing u stencil"),("missing_v","Missing v stencil"),("nearest","Nearest chart fallback")):
        ax[1].plot(t,tail[col],label=label)
    ax[1].legend(ncol=2);ax[1].set_ylabel("Points")
    target=frames[frames.window.eq("shield_late")]
    for col,label in (("pred_conditional_ax_m","Prediction"),("fit_conditional_ax_m","Matcher"),("post_conditional_ax_m","UKF")):
        ax[2].plot(target.elapsed_s,target[col],".",label=label)
    ax[2].legend(ncol=3);ax[2].set_ylabel("Conditional axial error (m)");ax[2].set_xlabel("Shield1 return time (s)")
    for a in ax:a.axvline(255.7,ls=":",color="black")
    fig.tight_layout();fig.savefig(OUT/"shield_tail_support.png",dpi=140);plt.close(fig)
    pooled=rt[(rt.pair=="pooled")&~rt.window.eq("shield_late_pre_loss")]
    xx=np.arange(len(pooled.window.unique()))
    fig,ax=plt.subplots(figsize=(9,4))
    for shift,mode in ((-.18,"off"),(.18,"on")):
        block=pooled[pooled["mode"]==mode]
        ax.bar(xx+shift,block.core_ms_median,.32,label=f"{mode.upper()} median")
        ax.scatter(xx+shift,block.core_ms_p95,marker="_",color="black",s=70)
    ax.set_xticks(xx,pooled.window.unique(),rotation=18,ha="right")
    ax.set_ylabel("Core processing (ms); black marks P95");ax.legend()
    fig.tight_layout();fig.savefig(OUT/"runtime_comparison.png",dpi=140);plt.close(fig)

def main():
    eq=[]
    frame_rows=[]
    raw_rows=[]
    metrics=[]
    old=read(Path("/home/jian/m4_handoff_ws/run/full/F.csv"))
    for name,(d,s,l,r) in WINDOWS.items():
        trace_path=RUN/f"1/on/{d}/{'shield' if d=='shield' else s+'.csv'}"
        frames=cut(read(str(trace_path)+".directions.csv"),l,r)
        offline=cut(pull(1,"on",d,s),l,r)
        assert len(frames)==len(offline)==r-l
        metrics.append(count_direction(frames,name))
        frames["window"]=name
        scene="shield" if d=="shield" else s
        frames["scene"]=scene
        frames["elapsed_s"]=(frames.stamp-frames.stamp.iloc[0])/1e9+(l*.1 if d=="shield" else 0)
        if d=="shield":
            reference=pd.read_csv(RUN/"reference.tsv",sep=r"\s+",names=["stamp","rx","ry","rz"])
            frames=frames.merge(reference,on="stamp",how="left",validate="one_to_one")
            ref=frames[["rx","ry","rz"]].to_numpy()
            frames=frames.drop(columns=["rx","ry","rz"])
            axis=np.array([.975002,.22058,-.0267369])
            axis/=np.linalg.norm(axis)
            for label,keys in (("pred",["pred_x","pred_y","pred_z"]),("fit",["match_x","match_y","match_z"]),("post",POS)):
                frames[label+"_conditional_ax_m"]=(offline[keys].to_numpy()-ref)@axis
        frame_rows.append(frames)
        if name!="shield_late_pre_loss":
            raw=cut(read(str(trace_path)+".linearizations.csv"),l,r)
            raw["scene"]=scene
            raw_rows.append(raw)
        for p in (1,2,3):
            off=pull(p,"off",d,s);on=pull(p,"on",d,s)
            eq.append(compare(off,on,l,r,name,f"{p}_OFF_ON"))
            if d=="shield" and p==1:
                eq.append(compare(old,on,l,r,name,"historical_F_ON",history=True))
    frames=pd.concat(frame_rows,ignore_index=True)
    if not all(row["exact"] for row in eq):
        print("Exact equality mismatches:",[row for row in eq if not row["exact"]])
    raw=pd.concat(raw_rows,ignore_index=True)
    assert not raw.duplicated(["scene","frame","iter"]).any()
    assert ((raw.no_chart+raw.out_of_pixels+raw.empty_mask+raw.effective)==raw.selected).all()
    archive=OUT/"linearizations"
    archive.mkdir(exist_ok=True)
    for (scene,part),tab in raw.groupby(["scene",raw.frame//200],sort=True):
        tab.to_csv(archive/f"{scene}_{part*200:04}.csv.gz",index=False,compression={"method":"gzip","mtime":0})
    unique=frames[~frames.window.eq("shield_late_pre_loss")]
    summary=audit_math(raw,unique.set_index(["scene","frame"]))
    proposals=unique[unique.proposal.eq(1)]
    assert (proposals.source_frame+1==proposals.frame).all()
    assert ((proposals.stamp-proposals.source_stamp).between(1,200000000)).all()
    summary["causal_source_timestamp_checks"]=len(proposals)
    summary["not_at_fit_count"]=int(unique.last_at_end.eq(0).sum())
    summary["nonfinite_native_trial_count"]=int(raw.trials.fillna("").str.count("N").sum())
    support=[]
    columns=["scene","frame","stamp","iter","updates","selected","effective",*COLUMNS[:3],*COLUMNS[4:]]
    for label,items in [("first",raw.groupby(["scene","frame"],sort=False).head(1)),("last",raw.groupby(["scene","frame"],sort=False).tail(1))]:
        support.append(items[columns].assign(phase=label,source="ID"))
    support=pd.concat(support,ignore_index=True)
    audit=read(RUN/"audit/on/shield/support.csv")
    native=audit[audit.branch_counts_match.ge(0)]
    assert len(native)==12 and native.branch_counts_match.eq(1).all()
    summary["serial_h_b_audits"]=len(native)
    summary["serial_H_max_rel"]=float(native.H_relative_error.max())
    summary["serial_b_max_rel"]=float(native.b_relative_error.max())
    audit=audit.rename(columns={"pose":"phase","input":"selected","valid":"effective"}).assign(scene="shield")
    pd.concat([support,audit],ignore_index=True).to_csv(OUT/"MAP_SUPPORT_BREAKDOWN.csv",index=False)
    unique.to_csv(OUT/"FRAMEWISE_DIRECTION_RESULTS.csv",index=False)
    unique[["scene","window","frame","stamp","first_state","last_state","proposal","source_frame","source_stamp",
            "proposal_x","proposal_y","proposal_z","first_axis_x","first_axis_y","first_axis_z","valid_pair","angle_deg","false_proxy","updates"]].to_csv(OUT/"CAUSAL_DIRECTION_PREDICTION.csv",index=False)
    rt=compare_runtime()
    rt.to_csv(OUT/"RUNTIME_RESULTS.csv",index=False)
    pd.DataFrame(eq).to_csv(OUT/"EQUIVALENCE_RESULTS.csv",index=False)
    pd.DataFrame(metrics).to_csv(OUT/"CROSS_DATASET_RESULTS.csv",index=False)
    focus=[m for m in metrics if m["window"] in ("shield_early","shield_late_pre_loss")]
    coverage=all(m["current_coverage_pct"]>=50 and m["proposal_coverage_pct"]>=50 and m["pairs"]>=20 for m in focus)
    stable=coverage and all(m["good_pct"]>=90 and m["false_on_unqualified_pct"] is not None and m["false_on_unqualified_pct"]<=5 for m in focus)
    normal=all(m["proposal_coverage_pct"]<=5 for m in metrics if m["window"] in ("iilabs_east","iilabs_west"))
    runtime=rt[(rt.pair=="pooled")&(rt["mode"]=="on")]
    fast=all(runtime.core_median_increment_pct.le(5)&runtime.core_p95_increment_pct.le(5))
    status=lambda x:"PASS" if x else "FAIL"
    result=dict(task="M2-R2-MATCHER-NATIVE-CAUSAL-SUBSPACE-AND-SUPPORT",
                gates=dict(A="PASS",B=status(all(row["exact"] for row in eq)),C=status(coverage),D=status(stable),
                           E=status(normal and all(row["exact"] for row in eq if row["window"].startswith("iilabs"))),F=status(fast)),
                math=summary,directions=metrics,runtime=runtime.to_dict(orient="records"))
    (OUT/"results.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
    figures(frames,support,rt)
    print(json.dumps(result["gates"]))

if __name__=="__main__":
    main()
