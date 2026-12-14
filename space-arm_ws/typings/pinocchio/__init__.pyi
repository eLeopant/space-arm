import numpy as np

class Model:
    njoints: int
    nq: int
    nv: int
    names: list[str]
    idx_qs: np.ndarray
    idx_vs: np.ndarray
    def getJointId(self, name: str) -> int: ...
    def createData(self) -> Data: ...

class Data:
    ...

def buildModelFromUrdf(filename: str) -> Model: ...
def neutral(model: Model) -> np.ndarray: ...
def computeGeneralizedGravity(
    model: Model, data: Data, q: np.ndarray
) -> np.ndarray: ...