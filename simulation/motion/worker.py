"""One synchronous local pipe request per simulation step. No ROS daemon."""
import math
import os
from pathlib import Path
import sys
from types import SimpleNamespace as Message

from policy import Policies, header, vector


def parse(line, names):
    parts = line.split()
    action = parts.pop(0)
    data = list(map(float,parts))
    if len(data) != 5+3+3+4+7+4+3+3+2*len(names) or not all(map(math.isfinite,data)):
        raise ValueError("invalid motion request")
    reset,prepare,move,kick,recover = data[:5]
    control = Message(reset=reset, prepare=prepare, move=move, kick=kick, recover=recover,
                      action=action, velocity=data[5:8], head=data[9:11] if data[8] else None,
                      ball=None,destination=None,normal=None)
    stamp,x,y,conf = data[11:15]
    if stamp>0:
        control.ball=Message(header=header(stamp),x=x,y=y,confidence=conf)
    if data[15]:
        control.destination=vector(*data[16:19])
        control.normal=vector(*data[19:22])
    sensor = {name:data[32+2*i:34+2*i] for i,name in enumerate(names)}
    return sensor, data[22:26], data[26:29], data[29:32], control


def main():
    # Native packages may print diagnostics. Reserve a separate descriptor
    # for responses so even C-level stdout cannot corrupt the pipe.
    pipe = os.fdopen(os.dup(1),"w",buffering=1)
    os.dup2(2,1)
    names = sys.argv[2:]
    runtime = Policies(Path(sys.argv[1]).resolve(), names)
    print("READY",file=pipe)
    for tick,line in enumerate(sys.stdin,1):
        values,active,recovery,odom,damp = runtime.step(tick,*parse(line,names))
        print(active,recovery,int(damp),int(odom is not None),*(odom or []),
              *(v for joint in values for v in joint), file=pipe)


if __name__ == "__main__":
    main()
