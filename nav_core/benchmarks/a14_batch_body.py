"""Vectorized simulation-only QBot swept disk check on the same integer-ms samples."""
import numpy as np
from benchmarks.a13_fixed_clock import Body


class BatchedBody(Body):
    def segment(self,x,u,ms):
        t=np.arange(ms+1)/1000.
        z=self.p.model.step_batch(np.tile(x,(len(t),1)),np.tile(u,(len(t),1)),t)
        gap=float(self.world.distance(z[:,:2]).min()-self.p.footprint_radius)
        flag='collision' if gap<=0 else 'uncertain' if gap<=self.p.model.v_max*.0005 else None
        # Use the same scalar endpoint even if vector math differs in the last bit.
        end=self.p.model.step(x,u,ms/1000.)
        return end,gap,flag

    def peek(self,ms):
        x,cmd,t,pending=self.x,self.cmd,self.ms,self.pending
        gap=np.inf
        if pending is not None and pending[0]<=ms:
            x,gap,flag=self.segment(x,cmd,pending[0]-t)
            t,cmd,pending=*pending,None
            if flag:
                return x,cmd,pending,gap,flag
        x,d,flag=self.segment(x,cmd,ms-t)
        return x,cmd,pending,min(gap,d),flag
