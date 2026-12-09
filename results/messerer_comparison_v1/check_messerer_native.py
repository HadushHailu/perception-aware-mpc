import json,numpy as np
from perception_mpc.benchmarks.messerer import *
p,f,h,e=make_problem();nom=make_solver('author_nominal',p,f,h)
initial=(np.repeat(p['x0bar'][:,None],p['N']+1,axis=1),np.zeros((p['nu'],p['N'])))
reset_solver(nom,p,initial);assert nom.solve();warm=nom.get_sol();checks=[]
for method in ['author_nominal','author_open_loop','author_output_feedback']:
 args=(get_cost_stage(p),get_cost_terminal(p),p);kwargs={'constr_state':get_constr_state(p),'constr_contr':get_constr_contr(p)}
 if method=='author_nominal':raw=solverNominalMPC(get_dyn_nom(p),*args,**kwargs)
 elif method=='author_open_loop':raw=solverOpenLoopSMPC(f,*args,**kwargs)
 else:raw=solverOutputFeedbackSMPC(f,h,*args,**kwargs)
 raw.create_solver();configured=make_solver(method,p,f,h)
 for solver in [raw,configured]:reset_solver(solver,p,initial if method=='author_nominal' else warm);assert solver.solve()
 diff=float(np.max(np.abs(np.asarray(raw.get_value_u0())-np.asarray(configured.get_value_u0()))))
 np.testing.assert_allclose(raw.get_value_u0(),configured.get_value_u0(),atol=1e-9,rtol=1e-9)
 checks.append({'method':method,'native_vs_headless_first_control_max_abs_difference':diff})
print('NATIVE_BACKEND_CHECK',json.dumps(checks))
(ROOT/'results/messerer_comparison_v1/native_backend_check.json').write_text(json.dumps(checks,indent=2)+'\n')
