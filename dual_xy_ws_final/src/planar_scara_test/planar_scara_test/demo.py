"""Alternating visual MoveIt demonstration using collision-checked candidate IKs."""
import time
from .cli import run
def main():
 sequence=[('robot1',[[-.597150,-1.051875],[.859277,1.481159]]),('robot1',[[1.570796,0.]]),('robot2',[[-.712638,-1.048451],[.739687,1.477737]]),('robot2',[[1.570796,0.]])]
 for i,(arm,goals) in enumerate(sequence):
  run(arm,goals,True,f'results/demo_{i}_{arm}.json')
  if i in (0,2):time.sleep(2)
