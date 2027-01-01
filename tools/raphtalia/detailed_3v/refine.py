"""Densify both versions identically around low clearances, extremes and reversals."""
import csv
from pathlib import Path
import sys
from frames import primary, expand

# Neighbours of the first-pass minima, plus dense bands at both crossings
# of the fold by the right fingers. Shorter step inspected after tuning.
def extra(series):
    ticks=set()
    def around(center, radius=3):
        for t in range(center-radius,center+radius+1):
            ticks.update((t,1968-t))
    if series=='shortR':
        for t in (612,816,960):
            around(t,5)
        return sorted(ticks-set(primary(series)))
    for t in (360,480,672):
        around(t,7)
    if series=='wristR':
        around(747,37)
        around(192,9)
        around(888,3)
    elif series=='relaxR':
        around(312,15)
        around(480,10)
    elif series=='armL':
        around(630,12)
        for t in (612,648,576,540):
            around(t,5)
    elif series=='armR':
        around(672,20)
        around(612,5)
    else:
        for t in (144,372,612,864,960):
            around(t)
    return sorted(ticks-set(primary(series)))


if __name__=='__main__':
    work=Path(sys.argv[1])
    with (work/'extra.csv').open('x',newline='') as fp:
        writer=csv.writer(fp)
        writer.writerow(('series','tick'))
        for s in ('calmL','calmR','armL','armR','relaxR','wristR','shortR'):
            ts=extra(s)
            expand(work,s,ts)
            writer.writerows((s,t) for t in ts)
            print(s,len(ts))
