"""Validator optimization must preserve the frozen D1 comparison, including nonfinite cases."""
import ast,subprocess
import numpy as np
from experiments.d0_reaudit.trace import differences


def test_exact_value_fast_path_matches_frozen_d1_validator():
    original=subprocess.run(['git','show','d3769b6442339d77e355c9946ad0f359a2545d70:experiments/d0_reaudit/trace.py'],capture_output=True,text=True,check=True).stdout
    tree=ast.parse(original);definition=next(n for n in tree.body if isinstance(n,ast.FunctionDef)and n.name=='differences')
    module=ast.fix_missing_locations(ast.Module(body=[definition],type_ignores=[]));namespace={'np':np};exec(compile(module,'<frozen D1 comparison>','exec'),namespace)
    reference=namespace['differences'];rng=np.random.default_rng(3107)
    pairs=[(0.,-0.),(float('inf'),float('inf')),(float('-inf'),float('inf')),(float('nan'),float('nan')),(True,False),(None,None)]
    for value in rng.normal(size=100)*10**rng.uniform(-10,8,100):
        tolerance=1e-10+1e-10*abs(value)
        pairs.extend((float(value),float(value+factor*tolerance))for factor in [0,.5,1.,2.,-2.])
    for a,b in pairs:
        left={'nested':[a,{'flag':True,'counter':10}]};right={'nested':[b,{'flag':True,'counter':10}]}
        assert differences(left,right)==reference(left,right)
