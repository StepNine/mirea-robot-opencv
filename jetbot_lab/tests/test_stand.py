"""End-to-end check of two opposite responses at the simulation entry point."""
import csv
import os
from pathlib import Path
import subprocess
import tempfile

project = Path(__file__).resolve().parents[2]
runner = project/'experiments/run.py'
with tempfile.TemporaryDirectory(prefix='jetbot-ctest-') as workspace:
    for scenario in ('empty','static'):
        out = Path(workspace)/scenario
        env = {**os.environ,'GZ_PARTITION':f'jetbot_ctest_{os.getpid()}_{scenario}',
               'ROS_DOMAIN_ID':str(140+os.getpid()%40),'OPENBLAS_NUM_THREADS':'1'}
        subprocess.run(['python3',str(runner),str(out),scenario,'--seconds','5'],env=env,check=True)
        with (out/'control.csv').open() as f: rows=list(csv.DictReader(f))
        assert any(float(r['v'])>0 for r in rows), 'robot did not start'
        assert rows[-1]['state']==('WAIT' if scenario=='static' else 'TRACK'), rows[-1]
        if scenario=='static':
            assert float(rows[-1]['v'])==float(rows[-1]['w'])==0
        assert any(out.glob('*.jpg')) and (out/'truth.csv').stat().st_size>100
