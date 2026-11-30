"""Regression checks for unknown evidence, frozen controls, and causal logs."""
import argparse
from pathlib import Path

import numpy as np

from inherited import rows, CONFIG
from ray_model import Prediction, State, classify, log_block_support


def validate(path):
    p = Prediction(np.array([1., 1., 1., np.inf]), np.full(4,.018),
                   np.array([1,1,1,0],bool), np.zeros(4,bool), np.array([1,1,1,0],bool))
    state,_=classify(np.array([1., 1.20, .80, 1.]),p,True)
    assert state.tolist()==[State.MATCH,State.CONFLICT,State.OCCLUDED,State.UNKNOWN]
    state,_=classify(np.array([1., 1.20, .80, 1.]),p,False)
    assert state[1]==State.UNKNOWN
    source=np.repeat(np.array([[0.,0.,0.], [1.,0.,0.], [2.,0.,0.], [3.,0.,0.]]),4,axis=0)
    mask=np.array([[True]*16,[False]*16])
    arbitrary_cost=np.array([[.99]*16,[0.]*16])
    assert log_block_support(source,mask,arbitrary_cost,[0,1])[2] is None
    control=rows(path/"NEGATIVE_CONTROL_RESULTS.csv")
    for r in control:
        if int(r["seed"]) not in CONFIG["synth_holdout_seeds"] or r["arm"] not in ("V2","V5"):
            continue
        if r["case"] in ("C1","C6","C7"):
            assert r["outcome"]=="SELECTED" and float(r["selected"])==0.
        else:
            assert r["outcome"]=="AMBIGUOUS" and r["selected"]==""
    wall=rows(path/"EQUAL_WALL_CLOCK_COMPARISON.csv")
    assert all(float(r["deadline_elapsed_s"])+float(r["common_charged_s"]) < float(r["budget_s"]) for r in wall if r["kind"]=="candidate")
    synth=rows(path/"RAY_VISIBILITY_VALIDATION.csv")
    assert any(int(x["spurious_depth_when_exact_unknown"])>0 for x in synth if x.get("backend")=="POINT_MAP_VS_ANALYTIC")
    causal=rows(path/"ACTIVE_LOCALIZATION_RESULTS.csv")
    assert all(int(x["maps_per_scan_max"])<=1 for x in causal if x["scope"].startswith("EXECUTED"))
    print("Ray-state contract, censoring, holdout, wall deadlines and causal update cap verified")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("report",type=Path)
    validate(p.parse_args().report)
