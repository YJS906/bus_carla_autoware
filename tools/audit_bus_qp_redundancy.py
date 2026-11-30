#!/usr/bin/env python3
"""Prove redundant two-variable QP rows using exact binary-rational certificates.

Offline only. A row is removed only when BOTH bounds follow from nonnegative
combinations of remaining original inequalities. Float arithmetic screens pairs;
every accepted certificate is rechecked with Fraction.from_float, without epsilon.
"""
import argparse
import csv
import itertools
import json
import math
from collections import defaultdict
from fractions import Fraction as F
from pathlib import Path

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('prefix', type=Path)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
def read(suffix):
    return list(csv.DictReader(Path(str(a.prefix)+suffix).open()))
matrix = defaultdict(dict)
for r in read('-linear.csv'):
    matrix[int(r['row'])][int(r['col'])] = float(r['value'])
bounds = {int(r['row']): (float(r['lower']), float(r['upper'])) for r in read('-bounds.csv')}
groups = defaultdict(list)
for i, row in matrix.items():
    if len(row) == 2:
        groups[tuple(sorted(row))].append(i)
kept = set(bounds)
certificates = []
def inequality(i, side, columns):
    sign = 1. if side == 'upper' else -1.
    return (tuple(sign*matrix[i][c] for c in columns),
            bounds[i][1] if side == 'upper' else -bounds[i][0])
def prove(target, others):
    c, b = target
    cf, bf = tuple(map(F.from_float,c)), F.from_float(b)
    for key, (v, limit) in others:
        vf, lf = tuple(map(F.from_float,v)), F.from_float(limit)
        lam = cf[0]/vf[0]
        if lam >= 0 and lam*vf[1] == cf[1] and lam*lf <= bf:
            return [(key, lam)]
    for (key1,(u,bu)), (key2,(v,bv)) in itertools.combinations(others,2):
        det = u[0]*v[1]-u[1]*v[0]
        if det == 0 or not math.isfinite(det):
            continue
        l = (c[0]*v[1]-c[1]*v[0])/det
        m = (u[0]*c[1]-u[1]*c[0])/det
        if not (math.isfinite(l) and math.isfinite(m) and l >= 0 and m >= 0 and l*bu+m*bv <= b):
            continue
        uf,vf = tuple(map(F.from_float,u)),tuple(map(F.from_float,v))
        determinant = uf[0]*vf[1]-uf[1]*vf[0]
        if not determinant:
            continue
        lam=(cf[0]*vf[1]-cf[1]*vf[0])/determinant
        mu=(uf[0]*cf[1]-uf[1]*cf[0])/determinant
        if lam >= 0 and mu >= 0 and lam*F.from_float(bu)+mu*F.from_float(bv) <= bf:
            return [(key1,lam),(key2,mu)]
    return None
for columns, indices in groups.items():
    for i in indices:
        others=[((j,side),inequality(j,side,columns))
                for j in indices if j != i and j in kept for side in ['lower','upper']]
        proofs={side:prove(inequality(i,side,columns),others) for side in ['lower','upper']}
        if all(proofs.values()):
            # Independently recombine every accepted certificate before removal.
            for side, terms in proofs.items():
                target, limit=inequality(i,side,columns)
                combined=[F(0),F(0)]; rhs=F(0)
                for (j,s), coefficient in terms:
                    assert j in kept and j != i and coefficient >= 0
                    v,b=inequality(j,s,columns)
                    for k in range(2):combined[k]+=coefficient*F.from_float(v[k])
                    rhs+=coefficient*F.from_float(b)
                assert combined == list(map(F.from_float,target)) and rhs <= F.from_float(limit)
            certificates.append({'row':i,'columns':columns,'proofs':{
                side:[{'row':key[0],'side':key[1],'coefficient':str(value)} for key,value in terms]
                for side,terms in proofs.items()}})
            kept.remove(i)
out={'scope':__doc__,'original_rows':len(bounds),'kept_rows':sorted(kept),
     'removed_count':len(certificates),'certificates':certificates}
a.output.write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({'original_rows':len(bounds),'removed_rows':len(certificates),'kept_rows':len(kept)}))
