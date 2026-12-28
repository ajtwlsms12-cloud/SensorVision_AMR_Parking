"""Tk operator view. The camera thumbnails are Gazebo RGB bytes, not map renders."""
import csv
import math
from pathlib import Path
import tkinter as tk

from fleet import NAMES, PATH

BG='#101925'
PANEL='#182838'
TEXT='#e8f2fa'
MUTED='#9eb4cc'
CYAN='#5be6ca'
GOLD='#ffd082'


def xy(x,y):
    return 220+x*5,235-y*5


def rgb_image(master,msg,scale=2):
    header=f'P6\n{msg.width} {msg.height}\n255\n'.encode()
    return tk.PhotoImage(master=master,data=header+msg.data,format='PPM').zoom(scale,scale)


def twin_panel(root):
    from fleet_drive import Node, Image, LaserScan, front_clearance
    from functools import partial
    node=Node()
    boxes={}
    callbacks=[]
    images={}
    gaps={}
    def scan(name,msg):
        gaps[name]=front_clearance(msg)
    panel=tk.Frame(root,bg=BG)
    panel.pack()
    for i,name in enumerate(('front','rear')):
        box=tk.Label(panel,bg=BG,fg=CYAN,compound='top',font=('Sans',9))
        box.grid(row=0,column=i,padx=2,pady=4)
        boxes[name]=box
        for kind,suffix,method in ((Image,'camera/image',images.__setitem__),(LaserScan,'scan',scan)):
            callbacks.append(partial(method,name))
            node.subscribe(kind,f'/twin/{name}/{suffix}',callbacks[-1])
    panel.transport=(node,callbacks)
    def refresh():
        for name,box in boxes.items():
            if name in images:
                box.photo=rgb_image(root,images[name],1).subsample(2,2)
                box.config(image=box.photo)
            gap=gaps.get(name)
            text='WAIT' if gap is None else (f'{gap:.2f} m' if math.isfinite(gap) else 'clear')
            box.config(text=f'{name.upper()}   {text}')
        root.after(200,refresh)
    refresh()


class Dashboard:
    def __init__(self,root,fleet):
        self.root=root
        self.fleet=fleet
        self.selected=NAMES[0]
        self.last=None
        root.title('AMR   /   Fleet monitor')
        root.configure(bg=BG)
        root.resizable(False,False)
        title=tk.Frame(root,bg=BG)
        title.pack(fill='x',padx=16,pady=12)
        tk.Label(title,text='F1    /    250 BAYS',font=('Sans',15,'bold'),fg=TEXT,bg=BG).pack(side='left')
        self.summary=tk.Label(title,bg=BG,fg=CYAN,font=('Sans',10))
        self.summary.pack(side='left',padx=15)
        self.pause=tk.Button(title,text='Pause all',command=self.toggle,bg=CYAN,fg=BG,width=12)
        self.pause.pack(side='right')
        root.bind('<space>',lambda _:self.toggle())
        content=tk.Frame(root,bg=BG)
        content.pack(padx=16)
        self.map=tk.Canvas(content,width=440,height=470,bg=PANEL,highlightthickness=0)
        self.map.pack(side='left')
        with (Path(__file__).resolve().parents[1]/'data/bays.csv').open() as f:
            for row in csv.DictReader(f):
                x,y=xy(float(row['x_m']),float(row['y_m']))
                self.map.create_rectangle(x-6,y-12,x+6,y+12,outline='#465d71',
                                          fill='#73899b' if row['occupied']=='1' else '#203447')
        self.map.create_line(*(xy(*p) for p in (*PATH,PATH[0])),fill='#41968f',width=2,dash=(5,4))
        self.map.bind('<Button-1>',self.pick)
        right=tk.Frame(content,bg=BG)
        right.pack(side='left',padx=(16,0))
        self.head=tk.Label(right,bg=BG,fg=TEXT,font=('Sans',13,'bold'))
        self.head.pack(anchor='w',pady=6)
        self.camera=tk.Canvas(right,width=320,height=180,bg='#07101a',highlightthickness=0)
        self.camera.pack()
        self.laser=tk.Canvas(right,width=320,height=174,bg=PANEL,highlightthickness=0)
        self.laser.pack(pady=(12,4))
        self.readout=tk.Label(right,bg=BG,fg=MUTED,font=('Sans',10))
        self.readout.pack(anchor='w')
        bar=tk.Frame(root,bg=BG)
        bar.pack(pady=12)
        self.buttons={}
        for n in NAMES:
            b=tk.Button(bar,text=n[-2:],bg=PANEL,fg=TEXT,width=3,padx=2,
                        command=lambda name=n:self.select(name))
            b.pack(side='left',padx=2)
            self.buttons[n]=b

    def select(self,n):
        self.selected=n
        self.last=None
        self.camera.delete('all')

    def pick(self,event):
        if self.fleet.frame:
            self.select(min(NAMES,key=lambda n:math.dist((event.x,event.y),xy(*self.fleet.frame[2][n][:2]))))

    def toggle(self):
        self.fleet.paused=not self.fleet.paused
        self.pause.config(text='Resume all' if self.fleet.paused else 'Pause all')

    def refresh(self):
        f=self.fleet
        n=self.selected
        self.summary.config(text=f'AMR  {len(f.frame[2]) if f.frame else 0}/15     LiDAR  {len(f.scan)}/15     RGB  {len(f.image)}/15')
        self.head.config(text=f'{n.upper()}    /    {f.status[n]}')
        self.map.delete('live')
        for name in NAMES:
            color=GOLD if f.status[name] in ('BLOCKED','WAIT','PAUSE') else CYAN
            self.buttons[name].config(bg=color if n==name else PANEL,fg=BG if n==name else color)
            if not f.frame:continue
            x,y,h=f.frame[2][name]
            a,b=xy(x,y)
            self.map.create_line(a,b,a+15*math.cos(h),b-15*math.sin(h),fill=color,width=3,tags='live')
            self.map.create_oval(a-10,b-10,a+10,b+10,fill=color,outline=TEXT if name==n else BG,width=2,tags='live')
            self.map.create_text(a,b,text=name[-2:],fill=BG,font=('Sans',8,'bold'),tags='live')
        msg=f.image.get(n)
        if msg is not None and self.last is not msg:
            self.photo=rgb_image(self.root,msg)
            self.camera.delete('all')
            self.camera.create_image(0,0,anchor='nw',image=self.photo)
            self.last=msg
        self.laser.delete('all')
        for r in (40,80,120,160):
            self.laser.create_arc(160-r,166-r,160+r,166+r,start=0,extent=180,style='arc',outline='#3c566a')
        self.readout.config(text='Waiting for scan')
        if n in f.scan:
            _,gap,scan=f.scan[n]
            for i,d in enumerate(scan.ranges):
                if not 0<d<=8:continue
                a=scan.angle_min+i*scan.angle_step
                x,y=160-20*d*math.sin(a),166-20*d*math.cos(a)
                self.laser.create_oval(x-2,y-2,x+2,y+2,fill=GOLD if d<1.75 else CYAN,outline='')
            label=f'{gap:.2f} m' if math.isfinite(gap) else 'clear'
            self.readout.config(text=f'LiDAR   /   8 m view      Forward   {label}')


def monitor(fleet):
    root=tk.Tk()
    view=Dashboard(root,fleet)
    def refresh():
        view.refresh()
        root.after(150,refresh)
    def tick():
        fleet.step()
        root.after(45,tick)
    refresh()
    tick()
    root.mainloop()
