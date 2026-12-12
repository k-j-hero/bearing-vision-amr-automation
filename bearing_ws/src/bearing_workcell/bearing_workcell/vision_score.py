"""Score frozen responses without sending instructions to the master."""
from collections import Counter
from hashlib import sha256
import argparse
import csv
import json
from pathlib import Path

from .vision_matrix import CONDITIONS, DEFECT, expected
from .settings import BENCH


def disposition(result, target):
    part, quality, error = result
    if (error != 'NONE' or quality not in ('OK','NG')
            or (part not in BENCH['bearings'] and part != 'DUMMY_608')):
        return 'HOLD'
    if part != target:
        return 'WRONG_SIZE'
    return 'ACCEPT' if quality == 'OK' else 'DEFECT'


def score(folder, target='608ZZ'):
    rows = [json.loads(line) for line in (folder/'observations.jsonl').read_text().splitlines()]
    grouped = Counter()
    for r in rows:
        p = folder/r['input']
        if p.resolve().parent != folder.resolve() or sha256(p.read_bytes()).hexdigest() != r['sha256']:
            raise ValueError('Input integrity check failed')
        part = r['source'].split('-')[1]
        if r['gt'] != list(expected(part, r['condition'])):
            raise ValueError('Incorrect test label')
        grouped[part,r['source'],r['condition']] += 1
        r['source_part'] = part
        r['expected_route'] = disposition(r['gt'], target)
        r['predicted_route'] = disposition(r['observed'], target)
        r['match'] = (r['gt'] == r['observed'])
    if (len(rows) != len(BENCH['bearings'])*4*len(CONDITIONS) or
            any(count != 1 for count in grouped.values()) or
            any(sum(r['source_part']==part and r['condition']==c for r in rows)!=4
                for part in BENCH['bearings'] for c in CONDITIONS) or
            len(set(r['source'] for r in rows)) != len(BENCH['bearings'])*4):
        raise ValueError('Incomplete or duplicate matrix')
    return rows


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('folder', type=Path)
    parser.add_argument('--target',choices=list(BENCH['bearings']),default='608ZZ')
    opt=parser.parse_args()
    rows=score(opt.folder,opt.target)
    with (opt.folder/('scores-'+opt.target+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['입력','규격','조건','기대 종류','기대 판정','기대 오류','검출 종류','검출 판정',
                    '검출 오류','정답과 일치','기대 경로','관측 경로','처리 ms','왕복 ms'])
        for r in rows:
            w.writerow([r['input'],r['source_part'],r['condition'],*r['gt'],*r['observed'],r['match'],
                        r['expected_route'],r['predicted_route'],r['step_ms'],r['rtt_ms']])
    for k in CONDITIONS:
        group=[x for x in rows if x['condition']==k]
        print(k,sum(x['match'] for x in group),'/',len(group))
    for part in sorted(BENCH['bearings']):
        group=[r for r in rows if r['source_part']==part and r['condition'] in DEFECT|{'clear','dim'}]
        print(part,'size',Counter(r['observed'][0] for r in group),
              'marks',Counter(r['observed'][1] for r in group if r['condition'] in DEFECT))
    print('routes',Counter((x['expected_route'],x['predicted_route']) for x in rows))
    print('errors',[(x['input'],x['observed']) for x in rows if not x['match']])


if __name__=='__main__':
    main()
