from pathlib import Path
import json, subprocess
root=Path(__file__).resolve().parents[1]
def run(fixture):
    text=(root/fixture).read_text()
    rows=text.splitlines()
    h,w=map(int,rows[0].split())
    grid=rows[1:h+1]
    start_goal=list(map(int,rows[h+1].split()))
    capacity,initial,cost,fault=map(int,rows[h+2].split())
    events=[json.loads(line) for line in subprocess.check_output([str(root/'build/demo'),'--simulate','--astar'],input=text,text=True).splitlines()]
    assert all(0<=e['row']<h and 0<=e['col']<w and grid[e['row']][e['col']]=='.' for e in events)
    return {'grid':grid,'start':start_goal[:2],'goal':start_goal[2:],'capacity':capacity,'initial':initial,'cost':cost,'events':events}
data={'success':run('sample-visual.txt'),'fault':run('sample-visual-fault.txt')}
assert data['success']['events'][-1]['event']=='route_completed'
assert data['fault']['events'][-1]['event']=='injected_fault'
(root/'docs/data.js').write_text('window.LAB_DATA = '+json.dumps(data,indent=2)+';\n')
print('Exported actual A* route telemetry for success and injected fault')
