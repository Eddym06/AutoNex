"""Resume una rampa $R: python -I resumen_rampa.py rampa.jsonl"""
import json, sys
R = []
for ln in open(sys.argv[1], encoding='utf-8'):
    l = json.loads(ln)['l']
    if l.startswith('$R '):
        try: R.append(json.loads(l[3:]))
        except Exception: pass
print(' t_ms  orden  real  duty   cm')
for r in R[::2]: print('%5d %6.1f %6.1f %5.2f %6.1f' % (r['t'], r['tgt'], r['v'], r['duty'], r['cm']))
cr = [r['v'] for r in R if r['tgt'] >= 99.9]
if cr: print('crucero (orden=pico): real media %.1f, min %.1f, max %.1f' % (sum(cr) / len(cr), min(cr), max(cr)))
sub = [r for r in R if r['tgt'] < R[0]['tgt'] + 999 and r['t'] < 700]
err = [abs(r['v'] - r['tgt']) for r in R if r['t'] > 80]
print('error medio |real-orden| %.1f cm/s, maximo %.1f' % (sum(err) / len(err), max(err)))
print('recorrido final %.1f cm' % R[-1]['cm'])
