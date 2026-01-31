from physim import KineticObject, StaticObject, RelationalObject

class Ball(KineticObject):
    def __init__(self,m=1,x=0,y=0,vx=0,vy=0,s=0.1,color=(0,0,0)):
        super().__init__(x,y,vx,vy,s,color)
        self.m = m

class FixedPoint(StaticObject):
    def __init__(self,*args):
        super().__init__(*args)

class Spring(RelationalObject):
    def __init__(self,obj_a,obj_b,k=1,l=None,w=0.01,color=(0,0,0)):
        super().__init__(obj_a,obj_b,w,color)
        self.k = k
        if l is None:
            self.l = (obj_a.pos - obj_b.pos).abs()
        else:
            self.l = l