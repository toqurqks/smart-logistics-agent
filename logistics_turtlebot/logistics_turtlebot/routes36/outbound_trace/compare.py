"""Compare a single, separately recorded outbound CSV with the frozen candidate."""
import argparse, json, csv, math
import numpy as np
from scipy.spatial import cKDTree
from points import ROOT,route

def compare(file):
    with open(file) as f: rows=list(csv.DictReader(f))
    if len(rows)<2:raise ValueError("CSV 표본 부족")
    pts=np.array([[float(p['x']),float(p['y'])] for p in rows])
    t=np.array([int(p['time_ns']) for p in rows])
    if np.any(np.diff(t)<=0) or not np.isfinite(pts).all():raise ValueError('좌표 또는 시간 오류')
    paths=json.loads((ROOT/'candidate.json').read_text())['legs']
    dist=[]
    for i,p in enumerate(route()):
        dist.append(np.linalg.norm(pts-p[:2],axis=1))
    j=0
    marks=[]
    for name,d in zip(['A','1','2','B'],dist):
        found=np.flatnonzero(d[j:]<=.065)
        if not len(found):return f'{name} 근방 기록 없음. 완주 비교 불가'
        j+=int(found[0]);marks.append(j)
    # Ignore the wait at A. Include only the first A-to-B traversal.
    marks[0]=int(np.flatnonzero(dist[0][:marks[1]]<=.025)[-1]) if np.any(dist[0][:marks[1]]<=.025) else marks[0]
    segs={p['segment'] for p in rows[marks[0]:marks[-1]+1]}
    out=[f'위치 기록 단절 또는 보정 {len(segs)-1}회. 6.5cm 이내 순차 통과 기준이며 도킹 성공 판정 아님']
    for a,b,path,name in zip(marks,marks[1:],paths,['A→1','1→2','2→B']):
        plan=np.array(path)[:,:2]
        xy=pts[a:b+1]
        d=cKDTree(plan).query(xy)[0]*100
        rev=cKDTree(xy).query(plan)[0]*100
        out.append(f'{name}  표본→후보 중앙값 {np.median(d):.1f}cm / P95 {np.percentile(d,95):.1f}cm / 후보→표본 최대 {max(rev):.1f}cm')
    return '\n'.join(out)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('csv');print(compare(p.parse_args().csv))
