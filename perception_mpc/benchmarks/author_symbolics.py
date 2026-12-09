"""Run pinned author operations with CasADi MX rather than expanded SX graphs.

No author file is edited. Python function code is reused with a local CasADi
namespace whose SX constructor produces MX symbols. This preserves the algebra,
but retains matrix solves as graph operations for the larger manipulator model.
Numerical equivalence to the original small problem is tested separately.
"""
import sys
import types
import casadi as ca
from perception_mpc.benchmarks.messerer import solverOutputFeedbackSMPC


class _MatrixGraphCasadi:
    SX=ca.MX
    SX_eye=staticmethod(ca.MX.eye)
    def __getattr__(self,name):return getattr(ca,name)


def matrix_graph_solver_class():
    helpers=sys.modules['ellipsoid_utils'];namespace=dict(vars(helpers));namespace['ca']=_MatrixGraphCasadi()
    for name,value in vars(helpers).items():
        if isinstance(value,types.FunctionType) and value.__globals__ is vars(helpers):
            namespace[name]=types.FunctionType(value.__code__,namespace,value.__name__,value.__defaults__,value.__closure__)
    original=sys.modules[solverOutputFeedbackSMPC.__module__];globals_=dict(vars(original));globals_['ca']=_MatrixGraphCasadi()
    for name in globals_:
        if name in namespace and isinstance(namespace[name],types.FunctionType):globals_[name]=namespace[name]
    methods={}
    for name,value in vars(solverOutputFeedbackSMPC).items():
        if isinstance(value,types.FunctionType):methods[name]=types.FunctionType(value.__code__,globals_,value.__name__,value.__defaults__,value.__closure__)
    return type('MatrixGraphOutputFeedbackSMPC',(solverOutputFeedbackSMPC,),methods)
