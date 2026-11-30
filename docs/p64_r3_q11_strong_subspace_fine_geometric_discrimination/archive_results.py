"""Build the review tables and reproducible figures from completed trials."""
import argparse
import json
from pathlib import Path
import shutil

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from assets import HERE, Q10B, matrix, public_cases, read_pcd, rows, vector, write
from evaluate import metrics, reference
from run import digest


def read_out(folder, name):
    return rows(folder/(name+".csv"))


def archive(root, out):
    cfg = json.loads((HERE/"protocol.json").read_text())
    final, ev, diagnostic, support, follow = [root / s for s in ("final","eval","diagnostic","support","followup")]
    for directory, names in (
        (ev, ("CANDIDATE_RECALL_RESULTS","CANDIDATE_RANKING_COMPARISON","WEAK_SUBSPACE_HYPOTHESIS_GENERATION",
              "MODULE_ABLATION_RESULTS","MODE_PRESERVING_REFINEMENT","AB_SUMMARY","REDUNDANCY_SUPPRESSION_RESULTS")),
        (final,("STRONG_DIRECTION_POINT_PRESERVATION","FINE_STRUCTURE_EXTRACTION_ANALYSIS",
                "INDEPENDENT_STRUCTURE_MATCHING","CANDIDATE_GEOMETRIC_DIFFERENCE","DEGENERACY_EVENT_MANIFEST")),
        (diagnostic,("CAUSAL_LOCAL_SUBMAP_DIAGNOSTIC","GEODE_PHYSICAL_DEGENERACY_DIAGNOSTIC")),
        (support,("SUPPORT_INTERSECTION_FORENSICS",))):
        for name in names:
            shutil.copy2(directory/(name+".csv"),out/(name+".csv"))
    shutil.copy2(final/"seal.json", out/"FIXED_TRIAL_SHA256.json")
    times = read_out(final,"runtime_breakdown")+read_out(support,"SUPPORT_RUNTIME")
    write(out/"runtime_breakdown.csv",times)
    refs = reference(cfg)
    cases = {c.name:c for c in public_cases(cfg)}
    synth = np.eye(4)
    synth[:3,3] = [.30,.04,-.03]
    manifest = {r["case"]:np.fromstring(r["axis_scaled"],sep=";") for r in read_out(final,"DEGENERACY_EVENT_MANIFEST")}
    assert digest(support/"SUPPORT_FACTORIAL_BLIND.csv")== (support/"support_sha256.txt").read_text().strip()
    variants = read_out(support,"SUPPORT_FACTORIAL_BLIND")
    followup = read_out(follow,"STRONG_SOLVER_MASK_FOLLOWUP_BLIND")
    for r in variants+followup:
        if r.get("pose"):
            c = r["case"]
            t0 = cases[c].origin if c in cases else synth
            r.update(metrics(matrix(r["pose"]),refs[c],manifest[c],t0,cfg))
    write(out/"SHARED_SUPPORT_FACTORIAL.csv", variants)
    write(out/"STRONG_SOLVER_MASK_FOLLOWUP.csv", followup)
    q10 = rows(Q10B/"ACTIVE_LOCALIZATION_RESULTS.csv")
    active = []
    accepted = sum(r["result"] == "ICP_CONTROL" for r in rows(Q10B/"ICP_INTERVENTIONS.csv"))
    for arm in ("HDL_ORIGINAL_IMU","TRIGGERED_ICP_FULL_GEOMETRY_CONTROL"):
        histories = [r for r in q10 if r["method"] == arm]
        if not histories:
            raise ValueError(arm)
        rms = lambda k: np.sqrt(np.mean([float(r[k])**2 for r in histories]))
        active.append(dict(arm=arm,scope="INHERITED_Q10_B_HILTI_WINDOW_NOT_Q11_V1",used=len(histories),
                           position_rmse_m=rms("full_translation_m"),angle_rmse_deg=rms("rotation_deg"),
                           replacements=accepted if arm=="TRIGGERED_ICP_FULL_GEOMETRY_CONTROL" else 0))
    active.append(dict(arm="Q11_B7",scope="NOT_RUN",used=0,replacements=0,
                       reason="Fixed-frame physical structure and ranking did not qualify for continuous V1"))
    write(out/"ACTIVE_LOCALIZATION_RESULTS.csv",active)

    fixed_comparison = read_out(ev,"AB_SUMMARY")
    witness = read_out(ev,"REDUNDANCY_SUPPRESSION_RESULTS")
    common = {r["case"] for r in witness if r["case"].startswith("W") and r["arm"]=="B6" and r["status"]=="EVALUATED"}
    subset_rows = []
    for arm in ("B0","B1","B2","B3","B4","B5","B6","FULL_PLANE","B7"):
        group = [r for r in read_out(ev,"MODULE_ABLATION_RESULTS") if r["case"] in common and r["arm"]==arm]
        if group:
            subset_rows.append(dict(arm=arm,n=len(group),cases=";".join(r["case"] for r in group),
                weak_rmse_mm=1e3*np.sqrt(np.mean([float(r["weak_scaled_m"])**2 for r in group])),
                strong_scaled_rmse_mm=1e3*np.sqrt(np.mean([float(r["strong_scaled_m"])**2 for r in group])),
                top1=sum(r["correct"]=="True" for r in group)))
    write(out/"PAIRED_COMBINATION_ABLATION.csv",subset_rows)
    make_figures(final, out, q10)
    archive_meta = {
        "status":"NEED_FINE_STRUCTURE_MATCHING_ADAPTATION",
        "start_sha":cfg["base_sha"],
        "data_status":{"IILABS":"three public development frames with signed stresses and sealed independent motion reference",
                       "Hilti":"frame 55 archival dense map/IMU reference, natural wrong match",
                       "GEODE":"isolated raw-scan geometry diagnostic",
                       "synthetic":"two controls with independently generated samples"},
        "candidate_generation":read_out(ev,"CANDIDATE_RECALL_RESULTS"),
        "fixed_trials":fixed_comparison,
        "matched_four_iilabs_trials":subset_rows,
        "active":active,
        "resource_peak_kib":max(int(x["peak_kib"]) for x in times if x.get("peak_kib"))
    }
    (out/"results.json").write_text(json.dumps(archive_meta,indent=2)+"\n")


def make_figures(fixed,out,q10):
    charts=out/"figures"
    charts.mkdir(exist_ok=True)
    data=read_out(out,"REDUNDANCY_SUPPRESSION_RESULTS")
    arms=("B0","B1","B2","B3","FULL_PLANE","B4","B5","B6")
    cases=sorted({r["case"] for r in data if r["case"].startswith("W")})
    z=np.full((len(arms),len(cases)),np.nan)
    for item in data:
        if item["case"] in cases and item["status"]=="EVALUATED":
            z[arms.index(item["arm"]),cases.index(item["case"])]=abs(float(item["weak_translation_m"]))*1e3
    fig, ax = plt.subplots(figsize=(8,5),constrained_layout=True)
    view=ax.imshow(z, vmin=0,vmax=400,cmap="viridis")
    ax.set(xticks=np.arange(len(cases)),xticklabels=cases,yticks=np.arange(len(arms)),yticklabels=arms,
           title="IILABS: absolute weak-axis error by fixed candidate ranking")
    for ij in np.ndindex(*z.shape):
        value = z[ij]
        ax.text(ij[1],ij[0],f"{value:.0f}" if np.isfinite(value) else "—",
                ha="center",va="center",color="white" if np.isfinite(value) and value<220 else "black")
    fig.colorbar(view,ax=ax,label="mm")
    fig.savefig(charts/"iilabs_ranking.png",dpi=125)
    plt.close(fig)

    vis=fixed/"visuals"
    key="Hilti_55"
    fig,ax=plt.subplots(figsize=(7,6),constrained_layout=True)
    for k,label,col,alpha in (("map","Independent E57 map, decimated","0.65",.25),
             ("scan","scan at IMU prediction","tab:blue",.65),("strong","strong subset","tab:green",.45),
             ("hypotheses","H1 centers","tab:red",.95),("correspondence_target","PCA correspondence proposals","tab:orange",.85)):
        p=read_pcd(vis/f"{key}_{k}.pcd")
        ax.scatter(p[:,0],p[:,1],s=7 if k=="hypotheses" else 3,alpha=alpha,label=label,c=col)
    ax.set(title="Hilti Exp18 frame 55, map-frame horizontal projection",xlabel="Map X (m)",ylabel="Map Y (m)",aspect="equal")
    ax.legend(loc="best",fontsize=8)
    fig.savefig(charts/"hilti_frame55_geometry.png",dpi=110)
    plt.close(fig)

    fig,ax=plt.subplots(constrained_layout=True,figsize=(7,5))
    for arm,col in (("HDL_ORIGINAL_IMU","tab:blue"),("TRIGGERED_ICP_FULL_GEOMETRY_CONTROL","tab:orange")):
        traj=np.array([matrix(r["pose"])[:3,3] for r in q10 if r["method"]==arm])
        ax.plot(traj[:,0],traj[:,1],label=arm,color=col)
    ax.set(title="Inherited Q10-B causal trajectories (dense-reference-covered subset)",xlabel="Map X (m)",ylabel="Map Y (m)",aspect="equal")
    ax.legend(fontsize=8)
    fig.savefig(charts/"inherited_hilti_trajectory.png",dpi=110)
    plt.close(fig)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run",type=Path)
    parser.add_argument("out",type=Path)
    a=parser.parse_args()
    archive(a.run,a.out)
