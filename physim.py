from PIL import Image, ImageDraw
from matplotlib import pyplot as plt
import numpy as np
import math
from tqdm.auto import tqdm

class Vector(np.ndarray):
    def __new__(cls,*components,dtype=np.float64):
        return super().__new__(cls,shape=(len(components),), buffer=np.array(components,dtype=dtype),dtype=dtype)

    def __repr__(self):
        return self.__str__()
    
    @property
    def x(self):
        return float(self[0])
    
    @property
    def y(self):
        return float(self[1])
    
    @property
    def z(self):
        return float(self[2])
    
    def abs(self):
        return math.sqrt((self**2).sum())
    
    def unit(self):
        if self.abs() == 0:
            return Vector(0,0)
        else:
            return self/self.abs()
    
    def copy(self):
        return Vector(*self,dtype=self.dtype)

class Renderer:
    def __init__(self, w, h, bg_color=(255,255,255), ratio=100, origin=(0.5,0.5),grid=True):
        """
        Parameters:
            origin(tuple[float,float]): 下をy軸正、右をx軸正とするときの中心点の位置割合
        """
        self.frames = [Image.new("RGBA",size=(w,h))]
        self.bg_color=bg_color
        self.draw = ImageDraw.Draw(self.frames[-1])
        self.w = w
        self.h = h
        self.ratio = ratio
        self.origin = origin
        self.grid = grid

    def __repr__(self):
        self.show_frame()
        return f"frames={len(self.frames)}"

    def show_frame(self,idx=-1):
        plt.clf()
        plt.imshow(self.RGBA2RGB(self.frames[idx]),extent=(
            -self.w*self.origin[0]/self.ratio,
            self.w*(1-self.origin[0])/self.ratio,
            -self.h*(1-self.origin[1])/self.ratio,
            self.h*self.origin[1]/self.ratio,
        ))
        if self.grid:
            plt.grid()
        plt.show()

    def new_frame(self):
        self.frames.append(Image.new("RGBA",size=(self.w,self.h)))
        self.draw = ImageDraw.Draw(self.frames[-1])
    
    def reset_frame(self):
        self.frames[-1] = Image.new("RGBA",size=(self.w,self.h))
        self.draw = ImageDraw.Draw(self.frames[-1])

    def clear_frames(self):
        self.frames = [Image.new("RGBA",size=(self.w,self.h))]
        self.draw = ImageDraw.Draw(self.frames[-1])

    def screen2cartesian(self,x,y):
        return (x-self.w*self.origin[0])/self.ratio, (self.h*self.origin[1] - y)/self.ratio

    def cartesian2screen(self,x,y):
        return self.w*self.origin[0] + x*self.ratio, self.h*self.origin[1] - y*self.ratio

    def circle(self,x,y,r=0.1,color=(0,0,0)):
        self.draw.ellipse((*self.cartesian2screen(x-r,y+r),*self.cartesian2screen(x+r,y-r)),fill=color)

    def line(self,x1,y1,x2,y2,w=0.01,color=(0,0,0)):
        self.draw.line((*self.cartesian2screen(x1,y1),*self.cartesian2screen(x2,y2)),fill=color,width=int(w*self.ratio))

    def arrow(self,x1,y1,x2,y2,w=0.01,head_size=0.1,color=(0,0,0),head_size_adjust=True):
        v_1 = Vector(x2,y2) - Vector(x1,y1)#矢印と同じベクトル

        if v_1.abs() > 0 and v_1.abs()<head_size and head_size_adjust:
            head_size = v_1.abs()

        if v_1.abs() > 0:
            v_2 = Vector(x2,y2) - v_1.unit()*head_size#矢じりの根元の位置ベクトル
            v_3 = v_1.unit()*head_size/2
            v_3 = Vector(v_3.y,-v_3.x)#矢じりの根元から矢じりの端へのベクトル
            v_4 = v_2+v_3#矢じりの端の位置ベクトル
            v_5 = v_2-v_3#矢じりの端の位置ベクトル
            v_6 = Vector(x2,y2) - v_1.unit()*head_size/2
            self.draw.polygon([
                (*self.cartesian2screen(x2,y2),),
                (*self.cartesian2screen(v_4.x,v_4.y),),
                (*self.cartesian2screen(v_6.x,v_6.y),),
                (*self.cartesian2screen(v_5.x,v_5.y),),
            ],fill=color)

            self.draw.line((*self.cartesian2screen(x1,y1),*self.cartesian2screen(x2,y2)),fill=color,width=int(w*self.ratio))

    def RGBA2RGB(self,img):
        background = Image.new("RGB", (self.w,self.h), self.bg_color)
        background.paste(img,mask=img.split()[3])
        return background

    def __len__(self):
        return len(self.frames)
    
    def animate(self,path,fps=10):
        converted_frames = [self.RGBA2RGB(frame) for frame in self.frames]
        converted_frames[0].save(path,save_all=True,append_images=converted_frames[1:],duration=1/fps*1000, loop=0)

class PhysimObject:
    def __init__(self,**kwargs):...
    def draw(self,renderer:Renderer,**kwargs):...
    def reset(self,**kwargs):...
    def step(self,dt,**kwargs):...


class KineticObject(PhysimObject):
    def __init__(self,x=0,y=0,vx=0,vy=0,s=0.1,color=(0,0,0)):
        self.pos = Vector(x,y)
        self.velocity = Vector(vx,vy)
        self.init_pos = Vector(x,y)
        self.init_velocity = Vector(vx,vy)
        self.force = Vector(0,0)
        self.force_total = Vector(0,0)
        self.velocity_total = Vector(0,0)
        self.s = s
        self.color=color
        self.trajectory = []

    def draw(self,renderer:Renderer):
        renderer.circle(self.pos.x,self.pos.y,self.s/2,color=self.color)

    def reset(self):
        self.pos = self.init_pos.copy()
        self.velocity = self.init_velocity.copy()
        self.trajectory = []
        self.force_total = Vector(0,0)
        self.velocity_total = Vector(0,0)

    def step(self,dt):
        self.force_total += self.force
        self.velocity_total += self.velocity

class StaticObject(PhysimObject):
    def __init__(self,x=0,y=0,s=0.03,color=(0,0,0)):
        self.pos = Vector(x,y)
        self.s = s
        self.color=color

    def draw(self,renderer:Renderer):
        renderer.circle(self.pos.x,self.pos.y,self.s/2,color=self.color)

class RelationalObject(PhysimObject):
    def __init__(self,obj_a,obj_b,w=0.01,color=(0,0,0)):
        self.obj_a = obj_a
        self.obj_b = obj_b
        self.w = w
        self.color=color

    def draw(self,renderer:Renderer):
        renderer.line(
            self.obj_a.pos.x,
            self.obj_a.pos.y,
            self.obj_b.pos.x,
            self.obj_b.pos.y,
            self.w,
            self.color,
        )

class SimulatorBase:
    def __init__(self,
                 renderer:Renderer,
                 objects,fps=20,dt=1/20,
                 steps_per_frame=10,
                 show_velocity=False,
                 velocity_ratio=1,
                 show_force=False,
                 force_ratio=1,
                 arrow_head_size = 0.1,
                 arrow_width=0.01,
                 velocity_arrow_color=(0,0,0),
                 force_arrow_color=(0,0,0),
                 show_trajectory = False,
                 trajectory_width=0.01,
                 trajectory_color=(0,0,0),
                 trajectory_expiry_sec = None #消えるまでの秒数(現実時間)
                 ):
        self.objects = objects
        self.fps = fps
        self.steps_per_frame = steps_per_frame
        self.renderer = renderer
        self.dt = dt#フレーム間の時間差
        self.show_velocity = show_velocity
        self.velocity_ratio = velocity_ratio
        self.show_force = show_force
        self.force_ratio = force_ratio
        self.arrow_head_size = arrow_head_size
        self.arrow_width = arrow_width
        self.velocity_arrow_color = velocity_arrow_color
        self.force_arrow_color = force_arrow_color
        self.show_trajectory = show_trajectory
        self.trajectory_width = trajectory_width
        self.trajectory_color = trajectory_color
        self.trajectory_expiry_sec = trajectory_expiry_sec
        
    def step(self,dt):...

    def simulate(self,duration,do_reset=True):
        if do_reset:
            self.reset()

        for i in tqdm(range(math.floor(duration*self.fps)),desc="simulating"):
            if i>0:
                self.renderer.new_frame()

            self.render()

            for j in range(self.steps_per_frame):
                self.step(self.dt/self.steps_per_frame)
                for obj in self.objects:
                    obj.step(self.dt/self.steps_per_frame)

    def render(self):
        if self.show_trajectory:
            for obj in self.objects:
                if isinstance(obj,KineticObject):
                    obj.trajectory.append(obj.pos.copy())
                    if self.trajectory_expiry_sec is None:#最古から計算
                        for i in range(len(obj.trajectory)-1):
                            self.renderer.line(*obj.trajectory[i],*obj.trajectory[i+1],self.trajectory_width,self.trajectory_color)
                    else:
                        for i in range(min(len(obj.trajectory)-1,self.trajectory_expiry_sec*self.fps),0,-1):#最古から計算
                            self.renderer.line(*obj.trajectory[-i],*obj.trajectory[-i-1],self.trajectory_width,self.trajectory_color+(int(255-i/(self.trajectory_expiry_sec*self.fps)*255),))
                            
        for obj in self.objects:
            obj.draw(self.renderer)

        if self.show_velocity:
            for obj in self.objects:
                if isinstance(obj,KineticObject):
                    self.renderer.arrow(*obj.pos,*(obj.pos+obj.velocity_total/self.steps_per_frame*self.velocity_ratio),self.arrow_width,self.arrow_head_size,self.velocity_arrow_color)
                    obj.velocity_total = Vector(0,0)
        
        if self.show_force:
            for obj in self.objects:
                if isinstance(obj,KineticObject):
                    self.renderer.arrow(*obj.pos,*(obj.pos+obj.force_total/self.steps_per_frame*self.force_ratio),self.arrow_width,self.arrow_head_size,self.force_arrow_color)
                    obj.force_total = Vector(0,0)
        
            
    def reset(self):
        self.renderer.clear_frames()
        for obj in self.objects:
            obj.reset()
    
    def animate(self,path):
        self.renderer.animate(path,self.fps)
        